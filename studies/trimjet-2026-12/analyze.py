#!/usr/bin/env python3
"""Gate verdict for the trim-jet study (rocket B, see README.md).

    python analyze.py RESULTS_DIR            # full report + verdict
    python analyze.py RESULTS_DIR --json     # machine-readable verdict

Reads the mc_batch files study.py wrote (`<phase>__<variant>.json`) plus
`frozen.json` ({"candidates": [...], "winner": "..."}) and `variants.json`.
Primary baseline = rocket B as it is today (no ballast); secondary = B + 100 g
ballast. A candidate must pass the gate against BOTH to count as a win over the
primary; the secondary table shows how much of the gain is just added mass.
"""
import collections
import json
import math
import os
import sys

LIMIT_M = 30.48
BASES = ("base", "ballast100")


def load(path):
    return [r for r in json.load(open(path, encoding="utf-8"))["rows"] if "error" not in r["summary"]]


def f(rdir, phase, name):
    p = os.path.join(rdir, "%s__%s.json" % (phase, name))
    return p if os.path.exists(p) else None


def ok(r):
    return bool(r["summary"]["landing_outcome"]["success"])


def rate(rows):
    return 100.0 * sum(map(ok, rows)) / max(len(rows), 1)


def wilson(k, n, z=1.96):
    if not n:
        return (float("nan"),) * 2
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return 100 * (c - h) / d, 100 * (c + h) / d


def paired(base, rows):
    """(rescued, lost, two-sided sign-test p, n common) on flights present in both."""
    a = {(r["seed"], r["i"]): ok(r) for r in base}
    b = {(r["seed"], r["i"]): ok(r) for r in rows}
    c = a.keys() & b.keys()
    resc, lost = sum(1 for k in c if b[k] and not a[k]), sum(1 for k in c if a[k] and not b[k])
    m = resc + lost
    p = min(1.0, 2 * sum(math.comb(m, i) for i in range(min(resc, lost) + 1)) / 2 ** m) if m else 1.0
    return resc, lost, p, len(c)


def common(base, rows):
    keys = {(r["seed"], r["i"]) for r in base} & {(r["seed"], r["i"]) for r in rows}
    return [r for r in base if (r["seed"], r["i"]) in keys], [r for r in rows if (r["seed"], r["i"]) in keys]


def factor_share(rows):
    """Percent of ALL flights that carry each failure code."""
    c = collections.Counter(x for r in rows for x in set(r["summary"]["landing_outcome"]["factors"]))
    return {k: 100.0 * v / max(len(rows), 1) for k, v in c.items()}


def contact_med(rows):
    v = sorted(abs(c["vel"][2]) for c in ((r["summary"].get("ground") or {}).get("contact") for r in rows) if c)
    return v[len(v) // 2] if v else float("nan")


def apogee(rows):
    a = sorted(r["summary"]["apogee_h"] for r in rows)
    return (a[min(len(a) - 1, int(0.99 * len(a)))], a[-1]) if a else (float("nan"),) * 2


def share(rows, key):
    return 100.0 * sum(1 for r in rows if r["summary"].get(key)) / max(len(rows), 1)


def gate(base, cand, p_need):
    """Pre-registered checks for one candidate vs one baseline on the same flights."""
    base, cand = common(base, cand)
    resc, lost, p, n = paired(base, cand)
    gain = rate(cand) - rate(base)
    fb, fc = factor_share(base), factor_share(cand)
    worst = max(((fc.get(k, 0.0) - fb.get(k, 0.0), k) for k in set(fb) | set(fc)), default=(0.0, "-"))
    ap99, apmax = apogee(cand)
    jet_pre = sum(1 for r in cand if r["summary"].get("jet_before_apogee"))
    checks = [
        ("success gain >= +5.0 pts", gain >= 5.0, "%+.1f pts (%d flights)" % (gain, n)),
        ("sign test p < %.3g" % p_need, p < p_need, "p = %.3g" % p),
        ("rescued:lost >= 3:1", resc >= 3 * lost and resc > 0, "%d : %d" % (resc, lost)),
        ("no failure code up > 1 pt", worst[0] <= 1.0, "worst %s %+.1f pts" % (worst[1], worst[0])),
        ("aborts / KF not up", share(cand, "abort_reason") <= share(base, "abort_reason"),
         "aborts %.1f %% vs %.1f %%" % (share(cand, "abort_reason"), share(base, "abort_reason"))),
        ("apogee max <= 30.48 m, jet never open before apogee", apmax <= LIMIT_M and jet_pre == 0,
         "p99 %.1f / max %.1f m, %d flights with jet before apogee" % (ap99, apmax, jet_pre)),
        ("lower median contact speed", contact_med(cand) < contact_med(base),
         "%.2f vs %.2f m/s" % (contact_med(cand), contact_med(base))),
        ("lower LEGS_BROKEN", fc.get("LEGS_BROKEN", 0.0) < fb.get("LEGS_BROKEN", 0.0),
         "%.1f %% vs %.1f %%" % (fc.get("LEGS_BROKEN", 0.0), fb.get("LEGS_BROKEN", 0.0))),
    ]
    return checks, gain


def width75(curve):
    """Widest contiguous delay range (ms) with success >= 75 %, linear crossings. curve: [(ms, %)]."""
    curve = sorted(curve)
    best, start = 0.0, None
    for (x0, y0), (x1, y1) in zip(curve, curve[1:]):
        if y0 >= 75 and start is None:
            start = x0
        if y0 >= 75 > y1:
            end = x0 + (x1 - x0) * (y0 - 75) / (y0 - y1)
            best, start = max(best, end - start), None
        if y0 < 75 <= y1:
            start = x0 + (x1 - x0) * (75 - y0) / (y1 - y0)
    if start is not None and curve[-1][1] >= 75:
        best = max(best, curve[-1][0] - start)
    return best


def table(rdir, phase, names, base_name="base"):
    bp = f(rdir, phase, base_name) or f(rdir, "P1", base_name)
    base = load(bp) if bp else None
    out = []
    for n in names:
        p = f(rdir, phase, n)
        if not p:
            continue
        rows = load(p)
        k = sum(map(ok, rows))
        lo, hi = wilson(k, len(rows))
        line = "| %s | %.1f %% [%.1f-%.1f] (%d) |" % (n, rate(rows), lo, hi, len(rows))
        if base is not None and n != base_name:
            b, c = common(base, rows)
            r, l, pv, _ = paired(b, c)
            line += " %+.1f pts, %d rescued / %d lost, p = %.3g |" % (rate(c) - rate(b), r, l, pv)
        out.append(line)
    return out


def main():
    rdir = sys.argv[1]
    var = json.load(open(os.path.join(rdir, "variants.json")))
    fz = json.load(open(os.path.join(rdir, "frozen.json"))) if os.path.exists(os.path.join(rdir, "frozen.json")) else {}
    names = lambda ph: sorted(n for n in var if os.path.exists(os.path.join(rdir, "%s__%s.json" % (ph, n))))
    verdict = {"gate": {}, "window": {}, "stress": {}}
    for ph, title in (("P2a", "P2a ideal bound (dev, vs base)"), ("P2b", "P2b realism (dev, vs base)")):
        if names(ph):
            print("\n## %s\n| Variant | Success | Paired vs base |\n|---|---|---|" % title)
            print("\n".join(table(rdir, ph, names(ph))))
    # ---- delay window (P2c) ----
    w = {}
    curves = collections.defaultdict(list)
    for n in names("P2c"):
        v = var[n]
        curves[v["window_of"]].append((v["true_delay_ms"], rate(load(f(rdir, "P2c", n)))))
    if curves:
        print("\n## P2c delay window (success vs true igniter delay; width of the >= 75 % range)")
        for k, c in curves.items():
            w[k] = width75(c)
            print("- %s: width %.0f ms  | %s" % (k, w[k], ", ".join("%d:%.0f" % (x, y) for x, y in sorted(c))))
        verdict["window"] = w
    # ---- holdout / fresh gate ----
    for ph, p_need in (("P4", 0.017), ("P5", 0.05)):
        for cn in (fz.get("candidates", []) if ph == "P4" else [fz["winner"]] if "winner" in fz else []):
            cp = f(rdir, ph, cn)
            if not cp:
                continue
            crow = load(cp)
            for bn in BASES:
                bp = f(rdir, ph, bn)
                if not bp:
                    continue
                checks, gain = gate(load(bp), crow, p_need)
                allpass = all(c[1] for c in checks)
                verdict["gate"]["%s/%s/vs_%s" % (ph, cn, bn)] = {"pass": allpass, "gain_pts": gain}
                print("\n## %s %s vs %s: %s (%+.1f pts)" % (ph, cn, bn, "PASS" if allpass else "FAIL", gain))
                for c in checks:
                    print("- [%s] %s: %s" % ("x" if c[1] else " ", c[0], c[2]))
    # ---- P6 stress ----
    win = fz.get("winner")
    if win:
        print("\n## P6 robustness (winner %s; success pts vs base under the same stress)" % win)
        stress = sorted({n.split("@", 1)[1] for n in names("P6") if "@" in n})
        for s in stress:
            wp = f(rdir, "P6", "%s@%s" % (win, s))
            bp = f(rdir, "P6", "base@%s" % s) or f(rdir, "P6", "base@nominal")
            if wp and bp:
                b, c = common(load(bp), load(wp))
                d = rate(c) - rate(b)
                need = -2.0 if s == "fails_closed" else -1.0
                verdict["stress"][s] = {"delta_pts": d, "pass": d >= need}
                print("- %-14s %+.1f pts  %s" % (s, d, "ok" if d >= need else "FAIL (need >= %+.0f)" % need))
    # ---- overall ----
    holdout = verdict["gate"].get("P4/%s/vs_base" % win, {}).get("pass") if win else None
    fresh = verdict["gate"].get("P5/%s/vs_base" % win, {}).get("pass") if win else None
    stress_ok = all(v["pass"] for v in verdict["stress"].values()) if verdict["stress"] else None
    wb = verdict["window"]
    window = (wb.get(win, 0) - wb.get("base", 0) >= 20) if win and wb else None
    verdict["overall"] = {"holdout": holdout, "fresh": fresh, "stress": stress_ok, "window_widens_20ms": window,
                          "WIN": bool(holdout and fresh and stress_ok)}
    print("\n## VERDICT\n%s" % json.dumps(verdict["overall"]))
    if "--json" in sys.argv:
        print(json.dumps(verdict, indent=1))


if __name__ == "__main__":
    main()
