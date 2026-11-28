# Build

Native CAD files are not included; STEP and STL exports are. Print files are in `CAD/stl/`, the assembly export is in `CAD/exports/`.

## 1. Print list

All parts are printed in PETG on a 0.4 mm nozzle (the print projects name PETG and 0.4 mm). Where several versions of a part exist, the "best reading" column is a guess from file order and from which CAD file was saved just before the STL. Every guess is marked `TODO (owner)` until confirmed.

| Part | STL file(s) | Best reading of the current one |
|---|---|---|
| Avionics Holder | `Avionics Holder.stl`, `Avionics Holder V2.stl` (same file size) | `Avionics Holder V2.stl`. The saved print project uses the V2 name. TODO (owner): confirm |
| Outer gimbal | `Outer GImbal.stl` | Only one version |
| Inner gimbal | `Inner GImbal.stl` | Only one version |
| Motor tube 29 mm | `Motor tube 29mm.stl` | Only one version |
| Lower leg ring | `Lower leg ring_1 V2.stl` | Only one version |
| Nose cone | `Nose Cone.stl`, `Nose Cone_V3.stl` | `Nose Cone_V3.stl` (newer; the nose cone CAD file was saved right before it). TODO (owner): confirm |
| Parachute bulkhead | `Parachute bulkhead_1.stl`, `Parachute Bulkhead_V3_P2.stl`, `Parachute Bulkhead_V4.stl`, `Parachute Bulkhead_V4.2.stl`, `Parachute Bulkhead_V4-2.stl`, `Parachute Bulkhead_V4.4.stl`, `Parachute Bulkhead_V4-11-3-26.stl` | `Parachute Bulkhead_V4.4.stl` (newest file; saved one minute after the V4 CAD file). TODO (owner): confirm, and say what `_P2`, `.2`, `-2` and `.4` mean |
| Parachute bulkhead piston | `Parachute Bulkhead piston V3.stl`, `... V4.stl`, `... V4 11-1-26.stl`, `... V4_P2.stl`, `... V5.stl` | `Parachute Bulkhead piston V5.stl` (newest; has a saved print project and its own CAD file). TODO (owner): confirm, and say what `_P2` means |
| Servo wheel | `Servo Wheel.stl`, `Servo Wheel-10-25-26.stl` | `Servo Wheel-10-25-26.stl` (newer, much larger file). TODO (owner): confirm |
| Servo gear pin | `Servo gear pin.stl`, `Servo gear pin_V2.stl`, `Servo gear pin-10-25-26.stl`, `Servo gear pin_10-31-26.stl` | `Servo gear pin_10-31-26.stl` (newest). TODO (owner): confirm |
| Unknown | `top_full_w_screen_n_cam.stl` | TODO (owner): which part is this, and is it part of this rocket? Nothing in the rocket CAD or code names a screen or camera |

CAD parts that have no STL in the print folder: Upper leg ring_1 V2, Upper leg, Upper leg connector, Lower leg, Lower leg connector, Landing Leg pad, Motor Coupler, Body. TODO (owner): for each, say whether it is printed, cut from carbon tube, or bought. If printed, add the STL.

Quantities from the assembly export: 4 upper legs, 4 upper-leg connectors, 8 lower legs, 8 lower-leg connectors, 4 leg pads. Other printed parts: 1 each.

### Print settings

Only three print projects were saved, so only these settings are recorded.

| Setting | Avionics Holder | Bulkhead V4 and piston V5 |
|---|---|---|
| Printer profile | SPARKX i7, 0.4 mm nozzle | same |
| Material | PETG, 260 C nozzle, 80 C bed (textured PEI) | same |
| Layer height | 0.2 mm | 0.1 mm |
| Walls | 7 | 2 |
| Top / bottom layers | 8 / 4 | 5 / 3 |
| Infill | 50 % gyroid | 15 % grid |
| Supports | tree (auto) | tree (auto) |
| Brim | auto | auto |
| Outer wall speed | 50 | 200 |

TODO (owner): print settings and orientation for the nose cone, gimbal rings, motor tube, leg ring, servo wheel and gear pin. TODO (owner): infill and wall count the gimbal rings need to survive motor thrust.

## 2. Other materials the repo names

| Item | Use |
|---|---|
| 3 in x 12 in cardboard mailing tube | Body sections |
| 5 mm x 3.5 mm carbon tube | Structural members, cut to length. TODO (owner): which parts and what lengths |
| Rubber bands | Pull the legs down and hold them together at the top |
| Nichrome wire, 0.2 mm | Burns through the leg rubber band |
| Heat-set inserts (M2, M2.5, M3) | Melted into printed parts for screws |
| M5 x 30 mm screws | Structural parts and test fixtures |
| RC pushrod linkage stoppers | Join the servo arms to the gimbal pushrods |
| Foam strip | Vibration damping around the electronics |
| Parachute, shock cord, spring | TODO (owner): size, material and spring rate are not recorded |

## 3. Assembly order

The repo does not contain an assembly instruction. What the files show:

1. The assembly export (`CAD/exports/`, newest file) contains: body, outer gimbal, inner gimbal, avionics holder, upper leg ring, lower leg ring, the legs (4 upper, 8 lower, 4 pads, 12 connectors) and the flight-computer board. It does not contain the nose cone, bulkheads, piston, servo wheel or motor tube.
2. The gimbal is two rings, outer and inner, one servo per axis. Bench-check the direction of each servo before closing anything up (section 4).
3. The legs fold up and are held by a rubber band over a nichrome wire. Fit a fresh band before each flight.
4. The parachute is pushed out by a spring and held by a latch on its own servo. Load the spring with `chute set`, then lock with `chute lock`.
5. Motors and e-match go in last, on the pad, with the pyro LiPo unplugged (README launch-day checklist).

TODO (owner): the real order (tube lengths, where each bulkhead sits, how the gimbal mounts in the motor tube, how the legs attach). Add exploded-view photos if available.

## 4. Bench checks before flight (from the repo)

Do these in order. Each one is described in the README, `SensorServoBenchTest/README.md` or `tools/hil/README.md`.

1. **Replace the `[MEASURE]` placeholders in `src/config.h`.** Weigh the rocket (`MASS_PAD_KG`, `MASS_DESCENT_KG`). Static-test the igniter chain for `IGNITION_DELAY_MS`. Check `CDA_M2`. Then run `python tools/burn_table.py` and the PC tests (see `docs/software.md`).
2. **Gate pulldowns.** With a meter, check about 10 k from each MOSFET gate to ground before connecting any e-match.
3. **IMU axes.** Run the sensor-servo bench rig (`SensorServoBenchTest/`). Stand the rocket nose up, tilt it, and watch the 3D model. If the long axis is not body +Z, fix `IMU_R_SB`.
4. **Calibration.** CLI `cal` (keep still about 4 s) and `zero` (baro reference).
5. **Servo direction test.** Run `cal`, tilt the nose toward body +X. The gimbal must push the tail back under the nose. If not, flip `SERVO_A_SIGN` or `SERVO_B_SIGN`. Repeat for +Y. Use `servotest` and `trim`.
6. **Parachute latch.** Use `chute deg <n>` then `chute save lock`, `chute save set`, `chute save open`. Time the swing with `chute cycle`. Check that the latch frees the door with the spring loaded across the wiggle angles `CHUTE_WIG_LOW_DEG` to `CHUTE_WIG_HIGH_DEG` (the config comment says to bench-check this).
7. **Battery readout.** Compare `status` against a multimeter and adjust `VBAT_DIVIDER`. Check the `pyro:` value with the pyro pack plugged in.
8. **Pyro channels, no motor.** `pyrotest land` (two-step typed confirmation, disarmed only, nothing connected) and `pyrotest legs` (burns the nichrome for 4 s). Time how long the band takes to part. Put that number in the simulator's band-cut field and check the margin.
9. **Bench sim.** Run the hardware-in-the-loop tests (`docs/software.md`): simulated pyros first, then LED loads, then a real e-match outdoors, then static fire. The HIL README lists the stages.
10. **Flight order.** Bench tests, then static TVC stand, then CHUTE_TEST flights (full TVC ascent, parachute at apogee), then landing attempts. Review the log after every flight.

Launch-day checklist: README section 7 (battery, SD card, mode, load chute, fresh leg band, rig motors and e-match last with the pyro pack unplugged, check `status` shows pyro 7.0 V or more and continuity on both channels, then `arm`).
