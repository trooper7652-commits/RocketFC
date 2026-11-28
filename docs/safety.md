# Safety

## Read this first

- This is an **experimental** hobby project. It is not a kit, not a tested design, and nothing here is advice.
- Status as the repo records it: **no real flight is recorded.** Two study files say "nothing has flown". The README says to measure from "the first flight log" and to fly the program in steps. Landing results (about 79 % upright landings) come from the repo's simulator, not from flights. What was measured on the real hardware: the rocket's mass (weighed) and the landing igniter's ignition delay (a static test). TODO (owner): update this paragraph the moment a flight happens, with what flew and what the log showed.
- The simulator says about 1 landing in 5 fails even when everything is measured, and about 3 in 4 fail if mass and ignition delay are only guessed. Treat every landing attempt as one that may crash.
- Anyone building this must follow their local rocketry safety code and the laws that apply to them. The README notes that propulsive-landing flights may fall outside club safety codes, so check with your club and your national and local rules before flying or even static-firing.
- This repo gives no instructions for making or modifying motors, igniters or any pyrotechnic. It only describes what this project's code and docs do with commercial parts.

## Limits recorded in the repo

| Limit | Value | Source |
|---|---|---|
| Apogee | At most 100 ft (30.48 m). Motors were chosen to fit. The E18W/E18W pair gives about 18 m median and 18.8 m worst case in simulation | `src/config.h` comment, README section 9, `studies/` |
| Motor class | No larger than a model rocket: 29 mm or smaller, G or smaller, 62.5 g propellant or less | `studies/motor-chute-study-2026-11-04/README.md` |
| Ascent motor | Must be plugged (no ejection charge): a vented forward charge would light the landing motor | same study, `tools/motors/AeroTech_E18W.eng` |
| Wind | The simulator's success rate collapses above about 4 m/s steady wind (tilt aborts take over) | same study |
| Tilt to light the landing motor | Less than 15 degrees (`TILT_IGNITE_MAX_DEG`) | `src/config.h` |
| Tilt at arming | Less than 5 degrees (`PREARM_TILT_MAX_DEG`) | `src/config.h`, `RocketFC.ino` |
| Batteries | Flight pack at least 7.0 V (`VBAT_MIN`). Pyro pack at least 7.0 V (`PYRO_VBAT_MIN`), landing mode only | `src/config.h` |

## Arming

- There is **no arm switch**. Plugging in the pyro LiPo is the arm of the pyro channels, so the pyros are live whenever it is connected. Plug it in last, on the pad. Never work on the pad with it connected.
- The flight computer itself is armed only by the `arm` command over USB from a laptop. It is the only way.
- `arm` is refused unless all of these hold: IMU healthy, barometer healthy, SD card present, flight battery at least 7.0 V, parachute latch commanded to LOCK, vehicle within 5 degrees of vertical, and a log file can be opened. In landing mode it also needs continuity on both the landing e-match channel and the leg nichrome channel, and the pyro pack at least 7.0 V.
- The latch check is commanded position only. There is no switch that proves the latch is seated. Check it by eye.
- Each MOSFET gate has a 10 k pulldown so a floating pin during boot cannot fire a channel. Check this with a meter before connecting an e-match.
- Pyro outputs are inhibited while disarmed. The bench `pyrotest` commands need two typed steps, work only when disarmed, and say "no motor/match connected". `stop` turns every pyro output off at once.
- The default mode is `CHUTE_TEST` (full TVC ascent, parachute at apogee). Fly this before any landing attempt. Set the landing mode with `mode land`. At arm, the beeper gives 2 beeps for chute test and 3 for landing, so you can hear which mode is set.

## Flight logic, as coded

| Stage | Rule (from `src/config.h` and `src/core/`) |
|---|---|
| Launch detect | More than 1.5 g along the long axis for 80 ms |
| Burnout | Below 0.35 g for 150 ms, with a backup timer |
| Apogee | Climb rate at or below 0 for 200 ms, with backups (altitude drop of 2.5 m, 30 s absolute) |
| Landing motor fire | In DESCENT, when estimated altitude falls to the table value for the descent rate (plus 1 m margin), and only if tilt is under 15 degrees, the altitude estimator is healthy, and the igniter has continuity |
| Ignition check | The landing motor must show above 1.3 g. If no thrust appears within 200 ms of the expected delay, it is a dud and the flight aborts to the parachute |
| Landing burn | TVC stays active. There are no aborts once the burn is confirmed. Hard cutoff at 5 s |
| Touchdown | Below 3 m, speed under 1 m/s, still for 0.8 s |

### Abort conditions

Any of these starts an abort:

- tilt over 30 degrees for 100 ms
- IMU failure
- altitude estimator unhealthy for 500 ms
- missed ignition window (fell below 4 m in DESCENT without firing)
- dud igniter

An abort **permanently inhibits the landing motor** and releases the parachute. If the abort happens during BOOST, it waits for motor burnout first. The parachute fires on abort even when the rocket is low (`ABORT_FIRES_CHUTE_ALWAYS = true`).

### Parachute behaviour

- The chute is pushed out by a spring and held by a latch on a servo (pin 23). The spring must not be able to back-drive the servo.
- On release, the accelerometer watches for the canopy. If none shows within 1.5 s, the code swings the latch back and releases again, up to `CHUTE_MAX_RELEASES` (4) times, then holds it open. A fast wiggle between 55 and 110 degrees is tried first for a stuck latch.
- After any flight release the latch returns to the loading position at touchdown or 7 s after the first release, whichever comes first.
- The rule in the repo notes is that on an abort the chute only has to open as soon as possible; surviving the fall or the fill distance is not a criterion.
- Boot behaviour: the latch restores to its last ground-commanded position, except after a watchdog or crash reset, or when the IMU shows the vehicle moving or away from about 1 g at power-up. Then it boots OPEN. A power loss in flight that reads a steady 1 g reboots into IDLE with the chute held in (set `CHUTE_BOOT_RESTORE = false` to always boot open). A loaded spring ejects the chute if the latch is open.
- The hardware watchdog has a 2 s timeout. A wedged processor resets, with the pyro inhibited, gimbal centered and the latch open.

### Landing legs

- A nichrome wire burns a rubber band that holds the legs up. It turns on when the landing burn is confirmed (`LEGS_DELAY_MS = 0`), and off at touchdown. An independent cutoff stops it after 6 s.
- The legs never deploy in CHUTE_TEST or after an abort.
- The wire glows for about 1 s after touchdown (touchdown needs 0.8 s of stillness). Keep it clear of anything flammable. It draws amps: power it from the pyro pack only.
- Timing is tight. In the simulator the vehicle reaches the ground about 2.9 s after the fire command, and the band must part within about 0.75 s. Time the real band on the bench.

## Test safety (from the repo docs)

- Static fire only where it is allowed, with the site clear. The HIL README gives a 9 m (30 ft) minimum for F/G-class motors and tells you to keep an extinguisher and water on hand. Follow your own range code if it is stricter.
- The hold-down must be rated well above the motor's peak thrust plus the side load at full gimbal deflection.
- Neither motor may have an ejection charge.
- Unload the chute spring, or tether the nose cone, for stand tests. Landing mode releases the latch on any abort, and the latch boots OPEN on a reset.
- The thrust stand needs the 10 k gate pulldown and a three-step arm sequence. Prove the fire channel with a lamp or LED load first, never a live e-match. Anchor the stand.
- Wait for motors to cool, and unplug the pyro pack first.
- Use a respirator for motor tests (the parts list names one; the smoke can be harmful).
- Do not use the HIL firmware for flight.

## Incremental program the repo recommends

Bench tests, then static TVC stand, then CHUTE_TEST flights, then landing attempts. Review the log after every flight. Do not tune until you have read it.

TODO (owner): range or site rules, minimum distances and a go/no-go weather limit for your own flights are not recorded beyond the 4 m/s wind figure above.
