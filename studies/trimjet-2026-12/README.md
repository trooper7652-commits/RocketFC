# Cold-gas trim jet: simulation study, rocket B

Question: would a small cold-gas "trim jet" (one downward nozzle on a solenoid valve, 1-4 N, switched
by the flight computer during the landing burn) make rocket B land more often than it does today?
This is a simulator-only idea check. Nothing in `src/` changes and no firmware port is part of it.

## Rocket B

TVC lander, no parachute, E18W ascent + E18W landing motor, 1.150 kg without motors. Pad mass is
1.284 kg (1.150 + 2 x (57 g motor + 10 g adapter)); descent mass 1.2633 kg. Baselines:

| Name | What |
|---|---|
| `base` (primary) | rocket B as it is today, no ballast |
| `ballast100` (secondary) | B + 100 g dead mass (the jet's own mass acts like ballast, so a win must be judged against this too) |

Apogee limit 30.48 m (100 ft) applies to every run.

## What was added (branch `trimjet-sim`, all off by default, jet-off flights are bit-identical)

- `tools/sim/vehicle.py`: `trim_jet_*` fields (thrust, mass, gas, Isp, valve delay, fade, nozzle arm, law,
  plus two truth-only knobs `trim_jet_scale` / `trim_jet_delay_scale` for stress runs).
- `tools/sim/plant.py`: valve delay, thrust fading as gas runs out, gas use (mass drops), +Z body force that
  reaches the accelerometer, contact and lift-off checks.
- `tools/sim/trimjet.py`: laws `always`, `predict`, `pre`, `predict_truth` (the last uses true state: upper bound only).
- `tools/sim/run.py`: sets the valve command each tick, logs jet columns only when a law is set.
- `tools/burn_table.py`: `--jet-n` / `--jet-tb0` (default output unchanged).
- `tools/sim/test_trimjet.py`: plain PASS/FAIL checks.

## Run it

Needs python3, numpy is not required here, and g++ (the flight core is compiled by `tools/sim/core.py`).
From the repo root:

    python3 tools/sim/test_trimjet.py
    python3 studies/trimjet-2026-12/study.py --workers $(nproc)
    python3 studies/trimjet-2026-12/analyze.py studies/trimjet-2026-12/results

`study.py` is resumable (finished runs are skipped). Raw JSON goes to `results/`, per-variant firmware copies
to `work/`; both are git-ignored. Phases (`--phases P1,P2a,...`): P1 baselines + jet-off identity check,
P2a ideal-jet bound (stops the study if the best gain is below +5 pts), P2b realism (CO2 16 g / CO2 25 g /
HPA, valve delay, fade, mass-only controls), P2c delay window, P4 holdout, P5 fresh seeds, P6 robustness.
Smoke test: `--phases P1 --n 5 --max-seeds 1 --workers 2 --results /tmp/smoke --work /tmp/smoke-work`.
Each variant needs its own burn table, which takes a minute or two of pure python; they are cached in `work/`.

Seeds: dev 101-103, holdout 701-710 (n = 200 per seed), fresh 901-910. Measured spreads (`mass_descent_kg` 1 %,
`ignition_delay_s` 5 %), `legs_cut_s` 0.75, mode `land`, plant mass from the variant's own `config.h`.

## Pre-registered gate (written before any holdout run)

A candidate is frozen after P2b (top 3 realistic variants on dev). The winner is the best of them on the
holdout. It must pass ALL of these against the primary baseline `base` (and the report also shows
`ballast100`) on the holdout (P4) AND on the fresh seeds (P5):

1. success at least +5.0 percentage points higher;
2. paired sign test p < 0.017 on the holdout (3 candidates) / p < 0.05 on fresh seeds, and rescued : lost >= 3 : 1;
3. no failure code up by more than 1 pt (share of all flights);
4. no increase in aborts / KF failures;
5. max apogee <= 30.48 m and the jet never open before apogee;
6. lower median contact speed and lower `LEGS_BROKEN` share;
7. every P6 stress is at least baseline - 1 pt, and "fails closed" at least baseline - 2 pts.

Window question: the jet widens the igniter-delay window only if the >= 75 %-success delay range
(P2c, true delay 560-700 ms) is at least 20 ms wider than the baseline's AND it beats the baseline at
+-15 % delay scatter (P6 `ign15`).

Fail on any item: nothing is ported and the report says which item failed.

## Notes and approximations

- Rocket A (chute) numbers from the earlier study do not apply; B's own baselines are measured in P1/P4/P5.
- The jet model is the fallback model of the physics notes: constant thrust that fades linearly as gas is
  used, mdot = F / (Isp g0), valve delay on open and close. Liquid carry-over, regulator droop and
  temperature dependence are not modelled; run a bench test before trusting any gain.
- Jet mass is added to the plant and to the burn table's vehicle mass; the firmware's `MASS_*` constants are
  rocket B's. `b` in a variant name is the share of jet thrust the burn table assumes (0 = table unaware).
- P2a uses an ideal jet (5 ms valve, unlimited gas, no fade, no mass).
- P6 uses dev seeds (not the holdout) so the holdout stays untouched.
