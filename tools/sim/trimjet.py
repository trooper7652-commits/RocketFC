"""Trim-jet control laws for the simulator (study only; never ported to src/).

A law sees only what the flight computer knows: Kalman altitude/velocity, FSM
state, tilt, when FIRE_LANDING was issued and the NOMINAL ignition delay /
motor / mass. `predict_truth` is the same law on the true state (upper bound).

    law = make_law(vcfg, snap)        # None when the jet is off
    pl.jet_cmd = law.cmd(t, out, plant_state, fire_t)

Laws: always | predict | pre | predict_truth. A jet never opens before the
FIRE_LANDING command (or, for `pre`, before descent), so never before apogee.
"""
import os
import re

import burn_table as bt

G = 9.80665
STOP_H = 0.3          # close below this altitude (no jet at touchdown)
HOP_M = 0.5           # a jet-on rise this far above the stop point counts as a hop
V_SOFT = 1.0          # predict opens only if the no-jet touchdown is faster than this


def _table(path):
    path = path or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "core", "burn_table.h")
    t = open(path, encoding="ascii").read()
    vmin, vstep = (float(re.search(r"constexpr float %s = ([-0-9.]+)f" % k, t).group(1)) for k in ("V_MIN", "V_STEP"))
    i = t.index("H_IGNITE[N]")
    vals = [float(x) for x in re.findall(r"([-0-9.]+)f", t[i:t.index("};", i)])]
    return bt.interp_factory(vmin, vstep, vals)


class Law:
    def __init__(self, name, vcfg, delay_s):
        self.name, self.v, self.delay = name, vcfg, delay_s
        self.motor = bt.Motor(vcfg.landing_eng_path)
        self.eject = bt.casing_kg(vcfg.ascent_eng_path)
        self.m_desc = vcfg.mass_descent_kg + getattr(vcfg, "trim_jet_mass_kg", 0.0)
        self.t_jet = vcfg.trim_jet_thrust_n
        self.valve = vcfg.trim_jet_delay_s
        self.hi = _table(vcfg.trim_jet_table) if name == "pre" else None
        self.pre_m = vcfg.trim_jet_param or 10.0
        self.on = False
        self.done = False       # latched off after stop / rise / low altitude
        self.next_t = 0.0

    def _sim(self, h, v, t_since_fire, jet):
        """Forward-sim the burn from (h, v up+); returns (touchdown speed down+, hop).
        jet: True = jet on from now (after the valve delay) while falling above STOP_H."""
        dt, m0, mo = 0.02, self.m_desc, self.motor
        t, rise, stopped_h = 0.0, 0.0, None
        while t < 8.0:
            tb = t_since_fire + t - self.delay
            m = m0 - mo.mass_burned(tb) - (self.eject if tb >= 0.0 else 0.0)
            f = mo.thrust(tb)
            if jet and t >= self.valve and v < 0.0 and h > STOP_H:
                f += self.t_jet
            a = f / m - G - 0.5 * 1.225 * self.v.cda_m2 * v * abs(v) / m
            v += a * dt
            h += v * dt
            t += dt
            if v >= 0.0 and stopped_h is None and tb > 0.0:
                stopped_h = h
            if stopped_h is not None and h - stopped_h > HOP_M:
                return -v, True
            if h <= 0.0:
                return -v, False
        return -v, True

    def cmd(self, t, out, s, fire_t):
        if self.done:
            return False
        h, v, truth = out["kf_alt"], out["kf_vel"], self.name == "predict_truth"
        if truth:
            h, v = s.pos.z, s.vel.z
        if self.name == "pre":
            if fire_t is None:
                # DESCENT only: pre_m above the ignition altitude for this fall speed
                self.on = (out["state"].name == "DESCENT" and v < -2.0 and h <= self.hi(-v) + self.pre_m)
                return self.on
        elif fire_t is None:
            return False
        if v >= 0.0 and fire_t is not None and t > fire_t + self.delay or h < STOP_H:
            self.done, self.on = True, False
            return False
        if self.name == "always" or self.name == "pre":
            self.on = True
        elif t >= self.next_t:  # predict / predict_truth, re-decided every 20 ms
            self.next_t = t + 0.02
            v0, hop0 = self._sim(h, v, t - fire_t, False)
            v1, hop1 = self._sim(h, v, t - fire_t, True)
            self.on = (not hop1) and v0 > V_SOFT and v1 < v0 - 0.2
        return self.on


def make_law(vcfg, snap):
    if vcfg.trim_jet_thrust_n <= 0.0 or not vcfg.trim_jet_law:
        return None
    if vcfg.trim_jet_law not in ("always", "predict", "pre", "predict_truth"):
        raise ValueError("unknown trim_jet_law " + vcfg.trim_jet_law)
    return Law(vcfg.trim_jet_law, vcfg, snap["ignitionDelayMs"] / 1000.0)
