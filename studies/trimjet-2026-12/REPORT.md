# Trim-jet study: findings (rocket B)

**Verdict: the jet does NOT pass the pre-registered gate. Nothing should be built or ported.**
No phase was skipped; P1-P6 all ran (2000 flights per holdout/fresh variant, 0 simulator errors).
Caveat: this is a simulator-only idea check; the jet model is idealised (see "bench" below).

## Results (success rate = lands upright and slow enough)

| Case | Baseline `base` (no ballast, primary) | Baseline `ballast100` (secondary) | Jet (CO2 16 g, 2 N-class, "predict" law) |
|---|---|---|---|
| Holdout P4 | 60.9 % | 80.4 % | 83.4 % |
| Fresh P5 | 58.7 % | 78.9 % | 83.9 % |
| Gain of jet vs base | +22.4 pts (P4), +25.2 pts (P5) | | rescued:lost 561:112 / 605:101 |
| Gain of jet vs ballast100 | +3.0 pts (P4), +4.9 pts (P5) | | rescued:lost 106:46 / 139:40 |

Ideal-jet bound (P2a) was +10 pts, so the study was allowed to continue. The "always on" and "pre-burn" jet laws
were much worse than no jet (they push the rocket up and it then falls and breaks); only the "predict" law
(fire only when the flight computer predicts a too-fast touchdown) helps.

## Gate items (vs primary baseline `base`)

Passed on both holdout and fresh seeds: gain >= 5 pts, sign test, rescued:lost >= 3:1, no aborts, apogee limit
(max 18.6 m, jet never open before apogee), lower median contact speed (1.70 vs 2.29 m/s), all P6 stress cases.

**Failed (so the gate fails):**
- Item 3: failure code up > 1 pt. `LEGS_BROKEN` rises by +4.2 pts (holdout) and +2.0 pts (fresh).
- Item 6: `LEGS_BROKEN` share is higher, 16.6 % vs 12.4 % (holdout), 16.1 % vs 14.2 % (fresh).
- Versus `ballast100` it also fails item 1 on fresh seeds (+4.9, needs +5.0) and on holdout (+3.0), plus the
  rescued:lost ratio and the same legs items.

In plain words: the jet turns many crashes into landings (mostly by avoiding the 17.8 % of baseline flights that
abort), but the landings it creates are often still hard enough to break legs, and 100 g of plain ballast
already captures most of the benefit. The jet's own mass matters: mass-only controls (jet mass, no thrust)
gave +23.3 pts on dev, almost the whole gain (jet-on: +27.1).

## Does the jet widen the ignition-delay window?

Window = range of true igniter delay (560-700 ms) with >= 75 % success.
Base 6 ms, ballast100 36 ms, jet 62 ms (66 ms with no gas fade). Widening is 56 ms vs base (>= 20 ms needed) and
the jet beats base at +-15 % delay scatter (+27.7 pts). So the window check passes, but only the 20 ms vs base
test is applied; vs ballast100 the jet is 26 ms wider. Real benefit, but not enough to rescue the gate.

## Top reasons it fails
1. Most of the gain is just added mass (ballast does the same job for free).
2. The jet cannot slow a touchdown enough to stop leg breakage; legs break more often because more flights now reach the ground.
3. HPA (compressed air) variant: +0.8 pts only (too little gas); CO2 25 g worse than 16 g (extra mass).
4. Wind: no gain at 0 m/s wind (+6.7) or 7 m/s (+0.0); it only helps at moderate wind (+70.7 at 3.5).

## If you ever want to build it, bench-measure first
Real thrust vs time and temperature (CO2 cools, liquid carry-over), valve open/close delay, gas used per burn,
thrust-line alignment through the centre of mass, and mass/position of the bottle and valve. The sim assumes
constant thrust fading linearly, no regulator droop, no liquid carry-over.

## Bug fixes made
None. Study phases P2b-P6 and analyze.py ran without errors, so no code was changed. All three test scripts
passed before the run (test_trimjet, test_landing_outcome, test_bridge).
