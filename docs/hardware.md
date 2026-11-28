# Hardware

Native CAD files are not included; STEP and STL exports are. Part descriptions below come from the CAD file names, the assembly export, and the repo docs. Anything the files do not say is marked `TODO (owner)`.

## 1. Mechanical parts

"Printed" means an STL exists for that part (see `docs/build.md`). The assembly export in `CAD/exports/` shows these quantities: 1 body, 1 outer gimbal, 1 inner gimbal, 1 avionics holder, 1 upper leg ring, 1 lower leg ring, 4 upper legs, 4 upper-leg connectors, 8 lower legs, 8 lower-leg connectors, 4 leg pads, plus the flight-computer board model. That export is older than the nose cone, bulkhead, piston and servo-gear parts, so it does not show them.

| CAD part (file name) | What it is | Printed or bought |
|---|---|---|
| Body | Airframe tube model. The parts list in the repo names 3 in x 12 in cardboard mailing tubes for the body sections | Bought (tube). TODO (owner): tube lengths and how many sections |
| Nose Cone | Nose cone. In the repo's 3D viewer it pops off and hangs on a shock cord | Printed |
| Parachute Bulkhead (_1, V2_1, V3, V4) | Bulkhead for the parachute release mechanism (from the name). Four generations in CAD | Printed |
| Parachute Bulkhead piston (V3, V4) | Piston for the spring ejection mechanism (from the name). A V5 exists only as STL and 3MF (no CAD file for it in the CAD folder) | Printed |
| Parachute ejection (assembly) | Assembly of the ejection mechanism | Assembly only |
| Spring parachute mechanism (assembly) | Assembly of the spring and its guide | Assembly only. TODO (owner): spring part and size |
| parchute servo assembly (assembly) | Parachute latch servo with its mounting | Assembly only |
| Rack and Pinion (assembly) | Rack-and-pinion assembly (from the name) | Assembly only. TODO (owner): what it drives and whether it is in the current design |
| Servo Wheel | Wheel on a servo (from the name). TODO (owner): which servo | Printed |
| Servo gear pin | Pin used with the servo wheel (from the name) | Printed |
| SG90_HORN | Model of a servo horn (for fit checks) | Bought (servo accessory) |
| pin | Small pin | TODO (owner): what it is and whether it is printed |
| cylin | Plain cylinder | TODO (owner): purpose |
| Outer GImbal | Outer gimbal ring | Printed |
| Inner GImbal | Inner gimbal ring | Printed |
| Motor tube 29mm | Tube for a 29 mm motor. The code assumes a 24 mm motor in a 24-to-29 mm adapter | Printed |
| Motor Coupler_1 | Coupler (from the name) | TODO (owner): what it joins, and whether it is printed (no STL found) |
| Avionics Holder | Holder for the flight computer (from the name) | Printed. A stress-analysis (FEA) folder for it is in the repo CAD folder |
| Upper leg ring_1 V2 | Ring that holds the upper ends of the legs | TODO (owner): printed? (no STL found) |
| Lower leg ring_1 V2 | Ring at the lower end of the leg set | Printed |
| Upper leg | Upper leg member. 4 per rocket | TODO (owner): material. The parts list names 5 mm x 3.5 mm carbon tube "for structural members" |
| Upper leg connector to UL Ring_4 | Joins an upper leg to the upper ring. 4 per rocket | TODO (owner): printed? (no STL found) |
| Lower leg_8 | Lower leg member. 8 per rocket | TODO (owner): material (see Upper leg) |
| Lower leg to lower G connector_8 | Joins a lower leg to the rest of the leg set (name says "lower G"). 8 per rocket | TODO (owner): printed? (no STL found) |
| Landing Leg pad_4 | Foot pad. 4 per rocket | TODO (owner): printed? (no STL found) |

The legs are folded up with a rubber band. A nichrome wire burns through the band during the landing burn and the legs swing down. The code treats the band as having to part within about 0.75 s (`LEGS_DELAY_MS` and its comment in `src/config.h`).

Other files in the CAD folders that are not rocket parts: `PID_Finder.py` (empty), `rocketControl.cpp` and `rocketControl.exe` (legacy files, purpose not recorded). Servo CAD models (`29KG_Servo_DS3218MG`) and a STEP model of the board sit next to the KiCad project (not part of the rocket CAD). TODO (owner): which servo type each of the three servos really is (see section 2).

## 2. Electronics parts

From the KiCad schematic (`Electronics/`), `src/config.h`, and the parts list in the repo. Quantities are per rocket.

| Part | Qty | What it does |
|---|---|---|
| Teensy 4.1 (no Ethernet) | 1 | Flight computer. 3.3 V logic, not 5 V tolerant. Uses its built-in microSD slot |
| BMI088 accelerometer + gyro (breakout) | 1 | Attitude. I2C |
| MS5611 barometer (GY-63 breakout) | 1 | Altitude. Same I2C bus. Keep it shaded from light and out of the airflow |
| Hobby servos, TVC gimbal | 2 | Move the gimbal rings, one per axis. The parts list names SG90 9 g micro servos. README says to use fast metal-gear micro servos. TODO (owner): which are fitted |
| Hobby servo, parachute latch | 1 | Holds and releases the spring latch. TODO (owner): servo model |
| IRLZ44N logic-level MOSFET | 2 | Low-side switch for each pyro channel (landing e-match, leg-release nichrome) |
| 10 k resistor | 2 | Gate pulldown on each MOSFET, so a floating pin cannot fire anything |
| 100 k resistor | 2 | Top of each continuity-sense divider (schematic R2, R4) |
| 33 k resistor | 2 | Bottom of each continuity-sense divider (schematic R3, R5) |
| 100 k and 33 k resistor, 0.1 uF 50 V capacitor | 1 each | Battery-voltage divider and filter on Teensy pin 16 (schematic R7, R8, C1). TODO (owner): confirm which resistor goes to which rail |
| Buzzer | 1 | Status beeps, driven with `tone()` on pin 8 (config). The parts list names a passive piezo buzzer |
| TSR 1-2450 DC-DC converter | 1 | Schematic U2: supplies the Teensy VIN from the main battery. TODO (owner): the parts list names other 5 V regulators, so confirm what is fitted |
| 5 V UBEC (MP2307 type) | 1 | Schematic A1: separate supply for the servos. README: servos never run from the Teensy 3.3 V rail |
| 2S LiPo, 7.4 V | 2 | One for computer and servos (schematic BT1), one for pyro only (BT2). Plug the pyro pack in last |
| Battery connectors | 2 | Schematic shows XT30 footprints |
| Servo connectors | 3 | Schematic shows 3-way screw terminals |
| microSD card | 1 | Flight log, 100 Hz CSV. TODO (owner): card size recommended |
| E-match | 1 per landing motor | Lights the landing motor. TODO (owner): type |
| Nichrome wire | about 1 piece | Leg-release wire (parts list: 0.2 mm). TODO (owner): length used |
| Rubber bands | several | Hold the legs up and together |
| Perfboard, hookup wire, solder, heat-set inserts, M2/M2.5/M3 and M5 screws, lever connectors, foam | as needed | Build materials. The repo has no counts. TODO (owner): which screws go where |

Not fitted: an arm switch (pin 9 is unused; the pyro LiPo connector is the arm).

The KiCad board is a hand-wired layout design. TODO (owner): whether the flown board was the KiCad PCB or a perfboard (the parts list names a 9 x 15 cm perfboard).

## 3. Motors and why

| | Choice | Why (from the repo) |
|---|---|---|
| Ascent motor | AeroTech E18W (RMS-24/40 reload in a 24 to 29 mm adapter), flown plugged (no ejection charge) | Fits the 100 ft (30.48 m) apogee limit. Apogee about 18 m in the simulator; the README quotes 15.5 m at the measured mass. Easy to buy |
| Landing motor | AeroTech E18W, plugged | Low thrust makes the landing forgiving. Simulator: about 79 % upright landings with mass and ignition delay measured, about 28 % if they are only guessed |

- Why plugged: a motor with an ejection or delay charge vents forward at burnout and would light the motor above it.
- The spent ascent casing and adapter (46.3 g) are pushed out of the tail when the landing motor lights. The burn table assumes this.
- Thrust curve: `tools/motors/AeroTech_E18W.eng`.
- Older choices, kept for the studies: AeroTech F10 (`tools/motors/AeroTech_F10.eng`) and Estes F15 (`tools/motors/Estes_F15.eng`, an approximate curve). The F10/F15 pair flew to about 73 m in the simulator, which breaks the apogee limit.
- Better simulated pairs exist (E15W/E15W about 85 %) but the study notes the E15W is out of production.
- Measured: liftoff mass 1.477 kg (1.343 kg without motors), landing-motor ignition delay 620 ms on a static test.
- Motor-to-motor thrust spread of 10 % is the main source of landing error in the simulator.

TODO (owner): where to buy a plugged E18W (the study says none is listed and a plugged forward closure for RMS-24/40 hardware could not be confirmed). This document gives no instructions for modifying or making motors.

## 4. Tools

| Tool | Used for |
|---|---|
| 3D printer, 0.4 mm nozzle, PETG | All printed parts. Settings are in `docs/build.md` |
| Soldering iron, solder, wire, perfboard | Flight computer and wiring harness |
| Multimeter | Check gate pulldowns, continuity dividers and battery readout before power |
| Kitchen scale | Weigh the rocket: the landing result depends on the real mass |
| Computer with USB | Upload firmware, run the CLI (115200 baud), run the simulator |
| Balance charger for 2S LiPo | Charging and storing the packs |
| Static test stand (`ThrustStand/`) | Measure motor thrust curve and the ignition delay. HX711 load cell, Arduino Uno or Nano |
| Sensor-servo bench rig (`SensorServoBenchTest/`) | Check IMU axes and servo directions |
| Respirator, extinguisher | Static fires. The parts list names a respirator; the stand README calls for an extinguisher |
