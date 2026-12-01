#!/usr/bin/env python3
"""Checks for the cold-gas trim-jet plant model, the burn-table jet term and the
control laws (trimjet.py). Plant-only checks need no flight computer; the last
one flies a whole closed-loop flight.

Run:  python tools/sim/test_trimjet.py
"""
import dataclasses
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import burn_table as bt  # noqa: E402
import plant as plant_mod  # noqa: E402
import trimjet  # noqa: E402
import vehicle  # noqa: E402
from plant import V3  # noqa: E402

failures = 0
G = 9.80665


def check(cond, msg):
    global failures
    print("  {}: {}".format("PASS" if cond else "FAIL", msg))
    if not cond:
        failures += 1


def coast(cfg, secs, cmd=False, dt=0.002):
    """Plant 100 m up, motors long burnt out, no drag; hold jet_cmd for secs."""
    cfg = dataclasses.replace(cfg, cda_m2=0.0, normal_force_coeff=0.0)
    pl = plant_mod.Plant(cfg)
    s = pl.state
    s.pos = V3(0.0, 0.0, 100.0)
    s.ascent_ignite_t = -100.0
    for _ in range(int(round(secs / dt))):
        pl.jet_cmd = cmd
        pl.step(dt, 0.0, 0.0)
    return pl


def main():
    base = vehicle.VehicleConfig()

    print("jet off = unchanged")
    a, b = coast(base, 1.0), coast(dataclasses.replace(base, trim_jet_law="always", trim_jet_delay_s=0.5), 1.0, cmd=True)
    check(a.state.vel.z == b.state.vel.z and a.state.pos.z == b.state.pos.z,
          "thrust 0 ignores the law/command (vz {:.6f} vs {:.6f})".format(a.state.vel.z, b.state.vel.z))

    print("constant thrust")
    cfg = dataclasses.replace(base, trim_jet_thrust_n=3.0, trim_jet_gas_kg=0.0, trim_jet_fade=0.0)
    pl = coast(cfg, 1.0, cmd=True)
    m = pl.mass_and_thrust(1.0)[0] + pl.jet_used_kg  # mass with no gas used (motors burnt out)
    want = 3.0 / m * (1.0 - cfg.trim_jet_delay_s)
    got = pl.state.vel.z + G * 1.0
    check(abs(got - want) / want < 0.01, "dv = T/m*(t-delay): {:.4f} vs {:.4f} m/s".format(got, want))
    want_kg = 3.0 / (cfg.trim_jet_isp_s * G) * (1.0 - cfg.trim_jet_delay_s)
    check(abs(pl.jet_used_kg - want_kg) / want_kg < 0.02, "gas used {:.2f} g vs {:.2f} g".format(
        1000 * pl.jet_used_kg, 1000 * want_kg))
    check(abs(pl.mass_and_thrust(1.0)[0] - (m - pl.jet_used_kg)) < 1e-12, "mass drops by the gas used")

    print("gas runs out")
    cfg = dataclasses.replace(base, trim_jet_thrust_n=3.0, trim_jet_gas_kg=0.004, trim_jet_fade=0.0)
    pl = coast(cfg, 2.0, cmd=True)
    check(pl.jet_f == 0.0 and abs(pl.jet_used_kg - 0.004) < 3e-5,
          "thrust 0 at the end, used {:.2f} g of 4 g".format(1000 * pl.jet_used_kg))

    print("fade")
    cfg = dataclasses.replace(base, trim_jet_thrust_n=3.0, trim_jet_gas_kg=0.01, trim_jet_fade=0.5)
    pl = coast(cfg, 1.0, cmd=True)
    check(abs(pl.jet_f - 3.0 * (1 - 0.5 * pl.jet_used_kg / 0.01)) < 5e-3 and pl.jet_f < 3.0,
          "thrust falls with gas used ({:.3f} N)".format(pl.jet_f))

    print("burn table term")
    mo = bt.Motor(os.path.join(bt.MOTORS_DIR, "AeroTech_E18W.eng"))
    r0 = bt.sim_burn(mo, 1.26, 0.004, 0.62, 12.0, 8.0)
    check(bt.sim_burn(mo, 1.26, 0.004, 0.62, 12.0, 8.0, extra_n=0.0, tb0=0.0) == r0, "extra_n=0 = unchanged")
    h0 = bt.find_h_ignite(mo, 1.26, 0.004, 0.62, 8.0)[0]
    h2 = bt.find_h_ignite(mo, 1.26, 0.004, 0.62, 8.0, extra_n=2.0)[0]
    check(h2 < h0, "2 N jet lowers the ignition height ({:.2f} m vs {:.2f} m)".format(h2, h0))

    print("laws")
    check(trimjet.make_law(base, {"ignitionDelayMs": 620.0}) is None, "no law when the jet is off")
    import core
    import run as run_mod
    dll = core.default_dll()
    for law in ("always", "predict", "pre"):
        cfg = vehicle.default_vehicle_config(dll)
        cfg.ground_model, cfg.legs_cut_s = "legs", 0.75
        cfg.trim_jet_thrust_n, cfg.trim_jet_law, cfg.trim_jet_mass_kg = 2.0, law, 0.12
        s = run_mod.simulate(cfg, mode="land", dll_path=dll, seed=1, record=False)["summary"]
        check(s["jet_used_kg"] >= 0.0 and not s["jet_before_apogee"] and s["apogee_h"] < 30.48,
              "{}: flight ok, jet open {:.2f} s, used {:.1f} g, outcome {}".format(
                  law, s["jet_open_s"], 1000 * s["jet_used_kg"], s["landing_outcome"]["label"]
                  if "label" in s["landing_outcome"] else s["landing_outcome"]["success"]))
    print("{} failure(s)".format(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
