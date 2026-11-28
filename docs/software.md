# Software

All paths are relative to the repo root. The repo is developed on Windows; the PC tools also use a g++ compiler and Python 3.

## 1. Toolchain

| Need | For | Notes |
|---|---|---|
| Arduino IDE 2.x, or `arduino-cli` | Build and upload firmware | Add the board URL `https://www.pjrc.com/teensy/package_teensy_index.json`, then install the **Teensy** board package |
| Library: Bolder Flight Systems BMI088 | IMU driver | Install from the Library Manager. Servo, SD, EEPROM and Wire come with the Teensy core. The MS5611 driver is in `src/hw/sensors.h` |
| g++ (C++17) and `make` | PC test harness and simulator core | The Makefiles have a workaround for MSYS2 on Windows. A native g++ also works |
| Python 3 | Tools, simulator, bench sim | `matplotlib`, `numpy`, `pygame`, `PyOpenGL`, `pyserial` are used. Install with `pip install matplotlib numpy pygame PyOpenGL pyserial` |

TODO (owner): exact versions that were used (Teensy package, BMI088 library, Python, g++). None are pinned in the repo, apart from `tools/tvc-sim/requirements.txt` and `SensorServoBenchTest/viz/requirements.txt`.

## 2. Build and flash the firmware

Set the pins, masses and thresholds in `src/config.h` first (everything marked `[MEASURE]` is a placeholder).

Arduino IDE: open `RocketFC.ino`, choose board **Teensy 4.1**, Verify or Upload.

Command line (the sketch folder must be named `RocketFC`, like the `.ino`; run these from the folder that contains it):

```
arduino-cli compile --fqbn teensy:avr:teensy41 RocketFC
arduino-cli upload  --fqbn teensy:avr:teensy41 -p <PORT> RocketFC
```

`<PORT>` is the Teensy's serial port. `python tools/hil/hil_ctl.py ports` lists them.

Regenerate the landing-burn table whenever mass, motor, ignition delay or drag changes:

```
python tools/burn_table.py
```

It rewrites `src/core/burn_table.h`. To use a different ascent motor: `python tools/burn_table.py --ascent-eng tools/motors/<motor>.eng`. Other options (`--mass`, `--delay-ms`, `--cda`) are in the script header.

### Serial CLI

USB serial at 115200 baud. Type `help`. The README section 5 lists every command (`status`, `cal`, `zero`, `arm`, `mode chute|land`, `servotest`, `chute ...`, `pyrotest ...`, `stop`, and others). `arm` can only be sent from the CLI.

### Log files

The flight log is written to the built-in microSD card as `FLIGHTS/flight_NNN.csv` at 100 Hz while armed and in flight.

## 3. PC tests (no hardware)

The flight logic in `src/core/` is plain C++ and runs on the PC.

```
cd tools/replay
make test
```

This regenerates the synthetic flights (`python tools/synth_flight.py`, written to `tools/replay/cases/`) and runs every assertion. There are 6 synthetic scenarios: nominal chute, nominal landing, dud igniter, high tilt, barometer glitch, stuck chute.

Further checks that need the simulator DLL (build it first, section 4):

```
python tools/sim/test_bridge.py            # DLL reproduces the C++ harness exactly
python tools/sim/test_landing_outcome.py   # landing pass/fail classifier
```

## 4. Closed-loop simulator

The simulator flies a modelled rocket around the real flight code (compiled into `tools/sim/rocketfc_core.dll`). It does not touch `src/`.

```
cd tools/sim
make                         # builds rocketfc_core.dll from ../../src
python dashboard.py          # simulator + flight-log dashboard (also opened by RocketFC Simulator.bat)
```

On Windows, `RocketFC Simulator.bat` in the repo root starts the dashboard. The first run compiles the DLL (about a second).

| Command | What it does |
|---|---|
| `python tools/sim/run.py [chute\|land]` | Headless nominal flight |
| `python tools/sim/sweep.py grid --param wind_mps --range -5 5 --n 11` | One-parameter sweep |
| `python tools/sim/sweep.py monte-carlo --n 200 --seed 7` | Random-dispersion runs |
| `python tools/sim/mc_batch.py --seeds 7 --n 200 --out mc_seed7.json` | Batch Monte Carlo with options (see its header) |
| `python tools/sim/mc_summary.py run_a.json run_b.json ...` | Compare runs |
| `python tools/sim/flight3d.py --drop -1` | 3D view of a 1 m/s straight-down drop. Needs `pygame` and `PyOpenGL` |
| `python tools/sim/reflight.py FLIGHTS/flight_NNN.csv [overrides.json]` | Feed a real log back through a patched build (open loop) |

Vehicle settings for the dashboard are in `tools/sim params/ver 1.json`. TODO (owner): that file holds a motor path from the machine it was saved on; set `ascent_eng_path` to `tools/motors/AeroTech_E18W.eng` before use.

Design studies that used the simulator are in `studies/` (see `studies/README.md`). Raw Monte Carlo result files are not in the repo.

TVC gain tuner (separate, standalone): `pip install -r tools/tvc-sim/requirements.txt`, then `python tools/tvc-sim/tvc_pid_tuner.py` (options `--method grid`, `--eng <file>`, `--out <dir>`, `--seed <n>`).

## 5. Hardware-in-the-loop (HIL) bench sim

The real Teensy runs the real flight code while a PC feeds it simulated sensor data. The HIL build is **not flight firmware**. It prints `HIL BUILD - NOT FOR FLIGHT` at boot. Reflash `RocketFC.ino` before any flight.

PC-only checks first (no Teensy):

```
python tools/hil/make_trace.py
python tools/hil/make_trace.py --preset abort
python tools/hil/test_hil.py        # all three cases must PASS
python tools/hil/test_live.py       # live-mode PC test, about 6 minutes
```

Build and upload the HIL firmware (USB type Dual Serial; close any serial monitor first):

```
python tools/hil/make_hil.py --profile e18w_1400g --upload <PORT>
python tools/hil/hil_ctl.py ports
```

Recorded-flight playback (`tools/hil/README.md` has the stage-by-stage procedure and safety checklist):

```
python tools/hil/hil_ctl.py load tools/hil/traces/nominal
python tools/hil/hil_ctl.py cli "mode land"
python tools/hil/hil_ctl.py cli "chute lock"
python tools/hil/hil_ctl.py cli arm
python tools/hil/hil_ctl.py go tools/hil/traces/nominal
python tools/hil/compare.py --trace tools/hil/traces/nominal --flight <csv> --imu <bin>
```

Live closed loop (the Teensy flies a simulated rocket in real time; pyro channels are simulated unless you opt in):

```
python tools/sim/dashboard.py        # then HIL bench...
python tools/hil/live_run.py --mode chute
python tools/hil/live_run.py --mode land --set dud_landing_igniter=true
python tools/hil/live_run.py --mode land --abort-at 1.5
python tools/hil/live_run.py --mode land --randomize --seed 7
python tools/hil/live_run.py --mode land --live-legs      # real nichrome; asks you to type LEGS
python tools/hil/live_run.py --mode land --live-landing   # real e-match channel; asks you to type FIRE
```

Exit code 0 means the PC twin agrees with the Teensy, 1 means it differs, 2 means a link or sequence error. Each run is saved under `tools/hil/sessions/`.

## 6. Log viewer

Two options for a flight log copied off the SD card:

```
python tools/plot_flight.py FLIGHTS/flight_NNN.csv     # writes flight_NNN_plots.png (needs matplotlib)
python tools/sim/dashboard.py                          # pick a real SD-card log as the source: same plots, state timeline, scrub bar, 3D view
```

The dashboard draws a simulated flight and a real log the same way, so they can be compared or overlaid.

## 7. Test rigs

| Rig | Run |
|---|---|
| Sensor and servo bench (`SensorServoBenchTest/`) | Upload `SensorServoBenchTest.ino` to the Teensy (board Teensy 4.1). Then `cd viz`, `pip install -r requirements.txt`, `python rocket_viz.py --demo` (no hardware), `python rocket_viz.py --list-ports`, `python rocket_viz.py --port <PORT>`. It holds copies of the flight attitude and control code; `python sync_core.py` recopies them and `python sync_core.py --check` reports stale copies. Its keys are `C` calibrate, `Z` zero, `X` axis check, `S` status |
| Thrust stand (`ThrustStand/`) | Arduino Uno or Nano, libraries LiquidCrystal and IRremote 4.x. `arduino-cli compile --fqbn arduino:avr:uno ThrustStand`, then `python tools/stand_capture.py --motor <name>` from inside `ThrustStand/`. Python needs `pyserial matplotlib`. Safety section of `ThrustStand/README.md` first |
| Early thrust-tester sketch (`ThrustStand/`) | Arduino sketch that reads an IR remote, shows the key code on an LCD, and switches an output on pin 9 (key code 12 on, 22 off). It does not read a load cell. Needs LiquidCrystal and IRremote 4.x |

## 8. Flight states, in one line

IDLE, ARMED, BOOST, COAST, APOGEE, then DESCENT, LANDING_BURN, TOUCHDOWN (FULL_LANDING mode) or DESCENT_CHUTE, TOUCHDOWN (CHUTE_TEST mode, or after any abort). Details are in the README section 4 and `docs/safety.md`.
