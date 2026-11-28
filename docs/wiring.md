# Wiring

Pin numbers are Teensy 4.1 pin numbers. Two sources were compared:

- **Code**: `src/config.h` (what the firmware drives).
- **Schematic**: `Electronics/` KiCad schematic. Signal nets were traced from the schematic file. Power-rail wires (battery to converters, servo power, sensor power) could not be fully traced from the file text, so check those in KiCad.

**The code and the schematic disagree on several pins (section 2). Do not wire from this table until the owner has said which one is right.** The "Code" column is what the firmware does today.

## 1. Pin table

| Teensy 4.1 pin | Code (`src/config.h`) | Schematic | Match |
|---|---|---|---|
| 2 | Gimbal servo A, body X torque (`PIN_SERVO_A`), 50 Hz PWM | Servo M1 "X-axis servo", PWM | yes |
| 3 | Gimbal servo B, body Y torque (`PIN_SERVO_B`), 50 Hz PWM | Servo M2 "Y-axis servo", PWM | yes |
| 4 | not used | Gate of MOSFET Q1, with 10 k pulldown (R1). Note text near Q1: "E-match to light descent motor" | **no** |
| 5 | not used | Gate of MOSFET Q2, with 10 k pulldown (R6). Note text near Q2: "Nichrome wire to cut rubber band holding legs up" | **no** |
| 6 | Landing-motor e-match gate (`PIN_PYRO_LAND`) | Buzzer BZ1 (+) | **no** |
| 7 | Leg-release nichrome gate (`PIN_PYRO_LEGS`) | not used | **no** |
| 8 | Buzzer (`PIN_BUZZER`) | not used | **no** |
| 9 | Arm switch (`PIN_ARM_SWITCH`): not fitted, `REQUIRE_ARM_SWITCH = false` | not used | yes |
| 13 | Built-in LED (`PIN_LED`) | not used | yes (on-board LED) |
| 14 (A0) | Continuity sense, landing channel (`PIN_CONT_LAND`) | Sense node of the Q2 channel (legs): R4 100 k to Q2 drain, R5 33 k to ground | **no** |
| 15 (A1) | Continuity sense, legs channel (`PIN_CONT_LEGS`) | Sense node of the Q1 channel (landing): R2 100 k to Q1 drain, R3 33 k to ground | **no** |
| 16 (A2) | Battery voltage (`PIN_VBAT`), `VBAT_DIVIDER = 6.0` (10 k : 2 k) | Divider R7 100 k and R8 33 k with C1 0.1 uF | **no** (values) |
| 18 (SDA) | I2C data, BMI088 and MS5611, 400 kHz | U3 BMI088 SDI/SDA and U4 MS5611 SDI/SDA | yes |
| 19 (SCL) | I2C clock, BMI088 and MS5611 | U3 BMI088 SCK/SCL and U4 MS5611 SCLK | yes |
| 23 | Parachute latch servo (`PIN_SERVO_CHUTE`), 50 Hz PWM | Servo M3 "Servo for Parachute latch", PWM | yes |
| VIN | Powered from the 5 V converter (README) | U2 TSR 1-2450 output to Teensy VIN | yes |
| GND | Common ground with servo supply and pyro battery negative | Teensy GND joined to battery 1 negative and the converter ground | yes |
| Built-in microSD | `BUILTIN_SDCARD` (`src/hw/logger.h`) | not drawn (on the Teensy board) | yes |

Which MOSFET is "landing" and which is "legs" in the schematic is read from the position of the two note texts, not from a net name. TODO (owner): confirm Q1 = landing e-match and Q2 = leg nichrome.

## 2. Mismatches between `src/config.h` and the schematic

| # | Item | Code | Schematic |
|---|---|---|---|
| 1 | Landing e-match gate pin | 6 | 4 (Q1) |
| 2 | Leg nichrome gate pin | 7 | 5 (Q2) |
| 3 | Buzzer pin | 8 | 6 |
| 4 | Landing continuity-sense pin | 14 | 15 |
| 5 | Legs continuity-sense pin | 15 | 14 |
| 6 | Continuity divider | 100 k over 10 k, `CONT_DIVIDER_RATIO = 11` | 100 k over 33 k (ratio about 4.0) |
| 7 | Battery divider | `VBAT_DIVIDER = 6.0` (10 k : 2 k) | 100 k and 33 k (ratio about 4.0), plus a 0.1 uF capacitor |
| 8 | Gate series resistor | none required in the repo | none drawn (the test stand design uses 100 to 220 ohm) |

Notes on the mismatches:

- Items 1 to 5 are all shifted or swapped consistently, so the schematic looks like an earlier or later pin plan. The code is what the firmware does; a board wired to the schematic would fire nothing and beep from the wrong pin.
- Item 6: the code's `CONT_THRESHOLD_V = 0.4` is a voltage at the divider. With the ratio wrong, the continuity and pyro-battery readings are wrong, which can refuse arming or accept a missing e-match.
- Item 7: wrong `VBAT_DIVIDER` gives wrong battery readings and a wrong "battery low" arming check. The README says to calibrate it against a multimeter using the `status` command.
- TODO (owner): decide which side is correct, then change either `src/config.h` or the schematic so they agree.

Schematic items that cannot be checked against the code:

- Power wiring (battery to U2 and the UBEC, servo supply, ground return from the pyro battery) is partly not traceable from the file text. The README rules still apply (section 3).
- U3 (BMI088) and U4 (MS5611) are drawn as bare chips with their mode, address, chip-select and power pins not connected in the file text. The repo and parts list use ready-made breakout boards (BMI088 breakout, GY-63). Wire the breakouts per their own pinouts. TODO (owner): confirm the I2C addresses and that the pins above are the only signal wires used.

Documentation mismatches (README and other docs against code):

| # | Where | Says | Code says |
|---|---|---|---|
| 9 | README feature list, section 1 and section 4; `tools/hil/README.md` | Leg nichrome comes on 1 s after the landing fire command | `LEGS_DELAY_MS = 0.0f`: on at ignition confirm, band must part within about 0.75 s |
| 10 | README section 4 | About 1.9 s for the band to part | Same constant comment: 0.75 s at most |
| 11 | README section 9 | Apogee about 15.5 m | `src/config.h` comment: about 18 m. Study files: 18.2 m median |
| 12 | `tools/hil/README.md` | Ignition delay "still a 500 ms guess" | `IGNITION_DELAY_MS = 620`, measured on a static test |
| 13 | README section 6 (beeps) | Faults 1 to 4 | `src/hw/status.h` also defines fault 6 (landing continuity), but `RocketFC.ino` never sets it; continuity is only checked at arm time |
| 14 | README section 5 (CLI table) | No `confirm` command | `src/hw/cli.h` has `confirm` (second step of `pyrotest`) |
| 15 | `src/config.h` header comment | Verify with `selftest` | No `selftest` command exists in `src/hw/cli.h` |
| 16 | `src/config.h` `CHUTE_STOW_AFTER_MS` comment | "the 6 releases end ~6.3 s after the first" | `CHUTE_MAX_RELEASES = 4` |
| 17 | Parts list in the repo | Estes F15 motors, a passive buzzer, SG90 plastic servos, DD4012SA and other 5 V regulators | Code and README: AeroTech E18W; README says metal-gear servos; schematic shows a TSR 1-2450 converter and an MP2307 UBEC |
| 18 | `ThrustStand/README.md` and `WIRING.md` | Motor tables mention the F15 as RocketFC's motor | RocketFC now uses the E18W |
| 19 | Early thrust-tester sketch (`ThrustStand/`) | IR receiver on pin 6 | `ThrustStand/WIRING.md`: IR receiver on D8; D6 is HX711 DOUT |

## 3. Power layout and rules (from the README and code)

- Two 2S LiPo packs. One powers the flight computer and, through a UBEC, the servos. A separate 2S pack powers only the pyro channels.
- Tie the pyro pack's negative to Teensy GND. Never tie the positives together. The MOSFET gates and the continuity dividers need the common ground.
- Servos get their own regulator. A servo stall must never brown out the Teensy. Check the rail with all three servos moving at once.
- The Teensy is 3.3 V and not 5 V tolerant.
- Each pyro channel is a logic-level N-channel MOSFET used as a low-side switch, with a 10 k gate pulldown to ground.
- Each drain also goes through a divider to an analog pin, which reads whether an e-match or nichrome wire is connected. With a load connected, each drain sits at the pyro battery voltage, so the same pins also read the pyro battery.
- The leg nichrome draws amps for several seconds. Power it from the pyro pack through a MOSFET rated for the current.
- There is no arm switch. Plugging in the pyro pack is the arm. Plug it in last, on the pad.
- Mount the IMU rigidly near the center of gravity. `IMU_R_SB` in `src/config.h` maps the sensor axes to the body axes and must match how the board sits.
- Barometer: open-cell foam over the port, vented bay, shaded from light.
- Servo signals: 1000 to 2000 us for the gimbal (`SERVO_MIN_US`, `SERVO_MAX_US`). Parachute servo: 500 to 2500 us over 0 to 180 degrees (`CHUTE_SERVO_US_AT_*`).
