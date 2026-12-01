#!/usr/bin/env python3
"""Trim-jet study driver, rocket B (lander, no chute, E18W / E18W). See README.md.

    python study.py --workers 8                      # everything (P1..P6)
    python study.py --phases P1,P2a --workers 2 --n 5 --max-seeds 1 --results /tmp/smoke --no-stop

Per-variant src/ copies (config.h masses + regenerated burn_table.h) go under
work/, raw mc_batch JSON under results/ (both git-ignored). Finished runs are
skipped, so the script can be re-run to resume. Works on Linux and Windows
(python3, numpy not needed here, g++ for tools/sim/core.py).
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RFC = os.path.abspath(os.path.join(HERE, "..", ".."))
SIM = os.path.join(RFC, "tools", "sim")
ENG = os.path.join(RFC, "tools", "motors", "AeroTech_E18W.eng")
sys.path.insert(0, os.path.join(RFC, "tools"))
sys.path.insert(0, HERE)
import analyze as A  # noqa: E402
import burn_table as bt  # noqa: E402

DRY_B, ADAPTER = 1.150, 0.010      # rocket B without motors (kg); 24 mm motor adapter (kg)
DEV, HOLD, FRESH = (101, 102, 103), tuple(range(701, 711)), tuple(range(901, 911))
MEAS = {"mass_descent_kg": 0.01, "ignition_delay_s": 0.05}
HW = {  # realistic hardware: jet+gas mass (kg), gas (kg), Isp (s), fade, valve delay (s)
    "ideal": dict(jm=0.0, gas=0.0, isp=45.0, fade=0.0, delay=0.005),
    "co2_16": dict(jm=0.12, gas=0.016, isp=40.0, fade=0.5, delay=0.015),
    "co2_25": dict(jm=0.17, gas=0.025, isp=40.0, fade=0.35, delay=0.015),
    "hpa": dict(jm=0.40, gas=0.050, isp=52.0, fade=0.05, delay=0.015),
}
STRESS = {  # name -> (plant, disp, ext, wind, jet_only)
    "thrust0.7": ({"trim_jet_scale": 0.7}, {}, [], None, True),
    "thrust1.2": ({"trim_jet_scale": 1.2}, {}, [], None, True),
    "delay_scatter": ({}, {}, ["trim_jet_delay_scale:0.5:2.0"], None, True),
    "fade0.5": ({"trim_jet_fade": 0.5}, {}, [], None, True),
    "fails_closed": ({"trim_jet_scale": 0.0}, {}, [], None, True),
    "ign10": ({}, {"ignition_delay_s": 0.10}, [], None, False),
    "ign15": ({}, {"ignition_delay_s": 0.15}, [], None, False),
    "wind0": ({}, {}, [], 0.0, False),
    "wind3.5": ({}, {}, [], 3.5, False),
    "wind7": ({}, {}, [], 7.0, False),
}

ARGS = None
VAR = {}   # name -> spec (persisted to results/variants.json)


def log(*a):
    print(*a, flush=True)


def loaded_kg(m):
    return m.total_kg + (ADAPTER if m.diameter_mm < 26 else 0.0)


def build_combo(bal_g, jm_kg, jn):
    """src/ copy for rocket B (+ballast), table for mass + jet jm_kg and assumed jet thrust jn -> DLL path."""
    name = "c_bal%d_jm%d_jn%d" % (bal_g, round(1000 * jm_kg), round(100 * jn))
    d = os.path.join(ARGS.work, "combos", name)
    done = os.path.join(d, "combo.json")
    if os.path.exists(done):
        return json.load(open(done))
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(os.path.join(d, "src", "core"))
    shutil.copy2(os.path.join(RFC, "src", "config.h"), os.path.join(d, "src", "config.h"))
    for f in os.listdir(os.path.join(RFC, "src", "core")):
        if f.endswith(".h"):
            shutil.copy2(os.path.join(RFC, "src", "core", f), os.path.join(d, "src", "core", f))
    m = bt.Motor(ENG)
    pad = DRY_B + 2 * loaded_kg(m) + bal_g / 1000.0
    desc = pad - m.prop_kg
    cfg = os.path.join(d, "src", "config.h")
    t = open(cfg, encoding="utf-8").read()
    consts = {"MASS_PAD_KG": pad, "MASS_DESCENT_KG": desc, "ASCENT_BURN_MS": 1000.0 * m.burn_time,
              "LANDING_BURN_MAX_MS": max(5000.0, 1000.0 * (0.62 + m.burn_time + 1.0))}
    for k, v in consts.items():
        t, n = re.subn(r"(constexpr\s+float\s+%s\s*=\s*)[-0-9.eE]+f" % k, r"\g<1>%.4ff" % v, t)
        assert n == 1, k
    open(cfg, "w", encoding="utf-8", newline="\n").write(t)
    cmd = [sys.executable, os.path.join(RFC, "tools", "burn_table.py"), "--eng", ENG, "--ascent-eng", ENG,
           "--mass", "%.4f" % (desc + jm_kg), "--out", os.path.join(d, "src", "core", "burn_table.h")]
    if jn:
        cmd += ["--jet-n", "%.3f" % jn]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, name + r.stderr[-2000:]
    r = subprocess.run([sys.executable, "-c", "import core,sys; print(core.build_from_src(sys.argv[1]))",
                        os.path.join(d, "src")], cwd=SIM, capture_output=True, text=True)
    assert r.returncode == 0, name + r.stderr[-2000:]
    info = {"name": name, "pad": round(pad, 4), "desc": round(desc, 4),
            "dll": r.stdout.strip().splitlines()[-1], "table": os.path.join(d, "src", "core", "burn_table.h")}
    json.dump(info, open(done, "w"), indent=1)
    return info


def jet_spec(T, law, b, hw, delay=None, fade=None, bal=0):
    """Variant spec: jet of nominal thrust T with law, table assuming b*T, hardware preset hw."""
    h = dict(HW[hw])
    if delay is not None:
        h["delay"] = delay
    if fade is not None:
        h["fade"] = fade
    name = "J%g_%s_b%g_%s" % (T, law, b, hw) + ("_d%d" % round(1000 * delay) if delay is not None else "") + \
           ("_f%g" % fade if fade is not None else "") + ("_bal%d" % bal if bal else "")
    return {"name": name, "bal": bal, "T": T, "law": law, "b": b, "hw": hw, "h": h}


BASE = {"name": "base", "bal": 0, "T": 0.0, "law": "", "b": 0.0, "hw": "ideal", "h": HW["ideal"]}
BALLAST = {"name": "ballast100", "bal": 100, "T": 0.0, "law": "", "b": 0.0, "hw": "ideal", "h": HW["ideal"]}


def run(phase, spec, seeds, n, label=None, plant=None, disp=None, ext=None, wind=None, extra=None):
    """One mc_batch run (skipped if its file exists). Returns the rows."""
    label = label or spec["name"]
    VAR.setdefault(label, {}).update(spec, **(extra or {}))
    out = os.path.join(ARGS.results, "%s__%s.json" % (phase, label))
    if ARGS.n:
        n = ARGS.n
    if ARGS.max_seeds:
        seeds = seeds[:ARGS.max_seeds]
    if not os.path.exists(out):
        h = spec["h"]
        info = build_combo(spec["bal"], h["jm"] if spec["law"] or spec.get("mass_only") else 0.0, spec["b"] * spec["T"])
        pl = {"legs_cut_s": 0.75, "trim_jet_thrust_n": spec["T"], "trim_jet_mass_kg": h["jm"],
              "trim_jet_gas_kg": h["gas"], "trim_jet_isp_s": h["isp"], "trim_jet_fade": h["fade"],
              "trim_jet_delay_s": h["delay"], "trim_jet_law": spec["law"], "trim_jet_table": info["table"]}
        pl.update(plant or {})
        cmd = [sys.executable, "mc_batch.py", "--seeds", *map(str, seeds), "--n", str(n), "--workers", str(ARGS.workers),
               "--mode", "land", "--dll", info["dll"], "--out", out + ".tmp",
               "--disp", *["%s=%s" % kv for kv in (disp if disp is not None else MEAS).items()],
               "--plant", *["%s=%s" % (k, json.dumps(v) if not isinstance(v, str) or v == "" else v) for k, v in pl.items()]]
        if ext:
            cmd += ["--ext", *ext]
        if wind is not None:
            cmd += ["--wind", str(wind)]
        r = subprocess.run(cmd, cwd=SIM, capture_output=True, text=True)
        assert r.returncode == 0, label + r.stderr[-3000:]
        os.replace(out + ".tmp", out)
        log("  ran %s__%s: %s" % (phase, label, r.stdout.strip().splitlines()[-1].split(": ", 1)[-1]))
    return A.load(out)


def save_variants():
    json.dump(VAR, open(os.path.join(ARGS.results, "variants.json"), "w"), indent=1)


def top(phase, names, k, exclude=("truth",)):
    """Top-k variant names by success count in this phase's files."""
    sc = []
    for n in names:
        p = A.f(ARGS.results, phase, n)
        if p and not any(x in n for x in exclude):
            sc.append((-sum(map(A.ok, A.load(p))), n))
    return [n for _, n in sorted(sc)[:k]]


def spec_of(name):
    return VAR[name]


def main():
    global ARGS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--phases", default="P1,P2a,P2b,P2c,P4,P5,P6")
    ap.add_argument("--results", default=os.path.join(HERE, "results"))
    ap.add_argument("--work", default=os.path.join(HERE, "work"))
    ap.add_argument("--n", type=int, default=0, help="override flights per seed in every run (smoke tests)")
    ap.add_argument("--max-seeds", type=int, default=0, help="use only the first K seeds of every set")
    ap.add_argument("--no-stop", action="store_true", help="do not stop after P2a when the best gain is < +5 pts")
    ARGS = ap.parse_args()
    os.makedirs(ARGS.results, exist_ok=True)
    vp = os.path.join(ARGS.results, "variants.json")
    if os.path.exists(vp):
        VAR.update(json.load(open(vp)))
    ph = set(ARGS.phases.split(","))
    fzp = os.path.join(ARGS.results, "frozen.json")
    fz = json.load(open(fzp)) if os.path.exists(fzp) else {}

    if "P1" in ph:
        log("P1 smoke / baselines (dev)")
        b = run("P1", BASE, DEV, 200)
        run("P1", BALLAST, DEV, 200)
        off = dict(BASE, name="offcheck", law="always")   # jet fields set, thrust 0: must equal base flight for flight
        o = run("P1", off, DEV[:1], 50, plant={"trim_jet_delay_s": 0.5})
        same = {(r["seed"], r["i"]): r["summary"] for r in b}
        ident = all(same.get((r["seed"], r["i"])) in (None, r["summary"]) for r in o)
        log("  jet-off identical to base on %d flights: %s" % (len(o), "PASS" if ident else "FAIL"))
        assert ident, "jet-off flights differ from baseline"
        save_variants()

    if "P2a" in ph:
        log("P2a ideal bound (dev, n=80/seed)")
        specs = []
        for T in (1, 2, 3, 4):
            specs += [jet_spec(T, "always", 0, "ideal"), jet_spec(T, "always", 1, "ideal"),
                      jet_spec(T, "predict", 0, "ideal"), jet_spec(T, "pre", 0, "ideal"),
                      jet_spec(T, "predict_truth", 0, "ideal")]
        for s in specs:
            run("P2a", s, DEV, 80)
        save_variants()
        base = A.load(A.f(ARGS.results, "P1", "base"))
        best = top("P2a", [s["name"] for s in specs], 1)[0]
        b, c = A.common(base, A.load(A.f(ARGS.results, "P2a", best)))
        gain = A.rate(c) - A.rate(b)
        log("  best ideal (not truth): %s  %+.1f pts vs base" % (best, gain))
        if gain < 5.0 and not ARGS.no_stop:
            log("STOP: ideal jet gains < +5 pts; later phases not run (rule in README). Run with --no-stop to override.")
            open(os.path.join(ARGS.results, "STOPPED_P2a.txt"), "w").write("best %s %+.1f pts\n" % (best, gain))
            return 0

    if "P2b" in ph:
        log("P2b realism (dev, n=80/seed)")
        a_names = [n for n in VAR if A.f(ARGS.results, "P2a", n)]
        cands = top("P2a", a_names, 2)
        specs = []
        for cn in cands:
            c = spec_of(cn)
            T, law, b = c["T"], c["law"], c["b"]
            specs += [jet_spec(T, law, b, hw) for hw in ("co2_16", "co2_25", "hpa")]
            specs += [jet_spec(T, law, b, "co2_16", delay=d) for d in (0.005, 0.030)]
            specs += [jet_spec(T, law, b, "co2_16", fade=f) for f in (0.0, 0.5)]
        for hw in ("co2_16", "co2_25", "hpa"):   # same mass, jet never fires: how much of any gain is just mass
            specs.append(dict(BASE, name="mass_only_" + hw, hw=hw, h=HW[hw], mass_only=True))
        for s in specs:
            run("P2b", s, DEV, 80)
        save_variants()
        real = [s["name"] for s in specs if not s["name"].startswith("mass_only")]
        fz = {"candidates": top("P2b", real, 3)}
        json.dump(fz, open(fzp, "w"), indent=1)
        log("  frozen candidates:", fz["candidates"])

    if "P2c" in ph:
        log("P2c delay window (dev, n=90/seed)")
        fz = json.load(open(fzp))
        for lab, spec in [("base", BASE), ("ballast100", BALLAST)] + [(c, spec_of(c)) for c in fz["candidates"]]:
            for ms in range(560, 701, 20):
                run("P2c", spec, DEV, 90, label="%s@d%d" % (lab, ms), plant={"ignition_delay_s": ms / 1000.0},
                    disp={"mass_descent_kg": 0.01, "ignition_delay_s": 0.0},
                    extra={"window_of": lab, "true_delay_ms": ms})
        save_variants()

    if "P4" in ph:
        log("P4 holdout 701-710, n=200/seed")
        fz = json.load(open(fzp))
        for spec in (BASE, BALLAST):
            run("P4", spec, HOLD, 200)
        for c in fz["candidates"]:
            run("P4", spec_of(c), HOLD, 200)
        fz["winner"] = top("P4", fz["candidates"], 1)[0]
        json.dump(fz, open(fzp, "w"), indent=1)
        save_variants()
        log("  winner on holdout:", fz["winner"])

    if "P5" in ph:
        log("P5 fresh 901-910, n=200/seed")
        fz = json.load(open(fzp))
        for spec in (BASE, BALLAST, spec_of(fz["winner"])):
            run("P5", spec, FRESH, 200)
        save_variants()

    if "P6" in ph:
        log("P6 robustness (dev, n=100/seed)")
        fz = json.load(open(fzp))
        w = spec_of(fz["winner"])
        run("P6", BASE, DEV, 100, label="base@nominal", disp=MEAS)
        run("P6", w, DEV, 100, label="%s@nominal" % w["name"])
        for s, (plant, disp, ext, wind, jet_only) in STRESS.items():
            d = dict(MEAS, **disp)
            run("P6", w, DEV, 100, label="%s@%s" % (w["name"], s), plant=plant, disp=d, ext=ext, wind=wind)
            if not jet_only:
                run("P6", BASE, DEV, 100, label="base@%s" % s, disp=d, ext=ext, wind=wind)
        save_variants()
    save_variants()
    log("done; verdict: python %s %s" % (os.path.join("studies", "trimjet-2026-12", "analyze.py"), ARGS.results))
    return 0


if __name__ == "__main__":
    sys.exit(main())
