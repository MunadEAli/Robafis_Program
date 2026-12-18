# ColonyAFIS firmware - notes for Claude

Firmware for the Université Marie et Louis Pasteur robot in ROBAFIS 2026 (ColonyAFIS track).
Munad (project manager) is building it step by step and learning as he goes: explain what you change and why, in plain words.
The full plan (modules, desk tests, integration steps, sensor fusion) is in `docs/ColonyAFIS_onboard_software_plan.pdf`. Read the relevant section before starting a new module.

## This PC
- The C: drive is nearly full. Install and download everything to D:, never to C:.
- PlatformIO Core lives in `D:\Tools\platformio` (`PLATFORMIO_CORE_DIR`). The `pio` command is `D:\Tools\platformio\penv\Scripts\pio.exe`. It is not on PATH, so call it by full path or from the PlatformIO terminal.
- VS Code is portable in `D:\Tools\VSCode`.
- The PC test compiler (MSYS2 gcc in `D:\Tools\msys64`, PATH entry `D:\Tools\msys64\ucrt64\bin`) is not installed yet. Until it is, `pio test -e test` will fail.

### AlHaitham's PC
- The notes above are for Munad's PC. Here `pio` is `~/.platformio/penv/Scripts/pio.exe` and the robot is on COM5.
- PC tests: put `C:\Program Files\GNU Octave\Octave-11.1.0\mingw64\bin` (g++ 15) first on PATH for the command, then `pio test -e test`. MSYS2 is installed without its gcc package.
- AlHaitham works on the `sam` branch.

## Work log
IMPORTANT: keep `docs/work_log.md` up to date. Every approach tried on the robot gets an entry with what was tried, the result (numbers and log name) and the decision, including what did not work. Update its "Current state" table too. Removed code that may come back is kept as a patch in `docs/experiments/`.

## PRIORITY: real hardware first
IMPORTANT: Munad wants code that runs on the MegaPi with real sensors and motors connected, tested physically on the desk while the robot is being built. Simulation (`hal_sim.cpp`, a `sim` env) comes later, only if time allows. Do not start simulation work unless he asks.

Each part gets a **desk-test program**:
- Create a PlatformIO env `hw_<part>` that `extends = env:megapi` and uses `build_src_filter` to build `src/hwtest/<part>.cpp` plus the shared code. Do not build `src/main.cpp` in these envs.
- The program prints readings to Serial and, once Bluetooth works, to Bluetooth too.
- It accepts simple single-letter serial commands, for example motor speed, open/close or start/stop, so Munad can test by hand.
- Upload with `pio run -e hw_<part> -t upload`.
- Port and slot numbers go in `config.h`. Ask Munad where each part is plugged in. Never guess.

Desk-test order:
1. Serial and Bluetooth
2. Ultrasonic
3. Line follower
4. Colour sensor (calibrate on real cubes)
5. Gyro and accelerometer
6. Drive motors and encoders (measure cm per pulse)
7. Arm motor (homing, position)
8. Gripper

Then combine the parts in this order:
1. Line following.
2. Detecting cubes while driving.
3. Picking a cube.
4. Spinning 180°.
5. Placing the cube.
6. The full auto-test scenario.

PC unit tests stay for the pure maths only (geometry, filters, strategy). They never block hardware work.

## Git branches
- Day-to-day work happens on `dev`. Commit and push there, including steps that are still in progress.
- `main` only gets finished steps: merge `dev` into `main` when a step's "done when" is met, with the measured numbers in the commit message.
- Raw monitor logs (`logs/device-monitor-*.log`, written by the monitor's log2file filter) are not committed. Keep the useful ones as `tests/results/<date>_<part>.csv`.

## Build and test
- Robot build: `pio run -e megapi`. Upload: `pio run -e megapi -t upload`. Serial monitor: `pio device monitor -b 115200`.
- PC unit tests: `pio test -e test` (Unity, native). Add `-v` to see the design report.
- GitHub Actions (`.github/workflows/check.yml`) runs `pio test -e test -v` and `pio run -e megapi` on every push and pull request.
- Any change to logic in `src/core/` gets a test in `test/`.

## Hardware
- MegaPi (ATmega2560, 8 KB SRAM). Use the Makeblock library (added to `lib_deps` at the HAL step).
- Motors:
  - 2× 185 rpm 9 V encoder motors for the drive and 1× 86 rpm motor for the rack-and-pinion arm, on SLOT1–3.
  - Driven with `MeEncoderOnBoard`. Encoder ISRs attach on `getIntNum()`, RISING.
  - The arm motor is on SLOT3 (confirmed 4 Dec 2026; desk test `hw_arm`). A positive PWM moves the arm OUT and its encoder counts up (`cfg::ARM_OUT_SIGN`; `hw_robot` key 3 = out, e = in, Munad 10 Dec). The inner end is a hard stop; the OUT end is NOT, and the arm must never pass it: 1300 encoder pulses from the inner end since the longer rack of 14 Dec 2026, with a little travel left beyond (AlHaitham, 15 Dec; old rack ~850). IMPORTANT: never drive the arm into its inner end: it damages the hardware (Munad, 10 Dec). There is no homing on it: 0 is the arm at start-up, or at `hw_robot` key 9 (= "it is in now", nothing moves), and 0 moves along whenever the arm goes farther in. The arm cannot be pushed in by hand, so key e moves it in from anywhere, not cut (Munad, 10 Dec). The pick's IN moves are cut `cfg::ARM_IN_STOP_PULSES` (20) + margin before 0, OUT moves at `cfg::ARM_OUT_MAX_PULSES` (1300). A proper inner-end solution comes later (Munad).
  - The gripper is a plain 2-wire DC motor (no encoder) on one of the 2-wire DC outputs next to the driver slots ("below slot 4", Munad 10 Dec; the label is not known yet, `hw_robot` key 6 tries 4A, 4B, 3A, 2A, 1A in turn, `cfg::GRIP_DC_OUT`). Photo, 10 Dec: the orange 2-pin plug is in the green terminal under PORT4, but slot 4 has NO driver module (empty headers), so none of the outputs moved it; it needs a driver module like slots 1–3 in slot 4. With a driver module in slot 4 (10 Dec) the gripper answers on output 4B, and +PWM OPENS it (`cfg::GRIP_CLOSE_SIGN = -1`; `hw_robot` key 4 = close, 5 = open). The shield's labels confirm the I2C rule: port 5 reads RX2 TX2 5V GND NC NC, ports 6–8 end in SDA SCL. Output B of each slot is the same driver channel as its encoder-motor socket. Drive these outputs with `digitalWrite`/`analogWrite` (`cfg::DC_OUT_*`), never Makeblock's `MeMegaPiDCMotor`: its constructor changes the PWM timers the wheels use.
- Sensors:
  - `MeLineFollower`: 0 = black, 1 = white.
  - Ultrasonic on the left side detects cubes; the measured width tells a cube from the opponent robot. In desk test 4 it was on port 6 of the RJ25 shield, signal on pin 63 (A9). On the assembled robot it was on port 8 (pin 66) on the morning of 9 Dec 2026, and on port 6 (pin 63) since that afternoon. Port 5 gave no echo on either pin; suspect the shield's 2×2 corner, so don't use port 5 until that is checked.
  - Do not use Makeblock's `distanceCm(60)`. In library 3.31 it ignores the 60 and waits for the whole echo pulse (tens of ms with nothing in range), and it returns the previous value if called again within 23 ms. Read the pin directly with `pulseIn(pin, HIGH, cfg::US_TIMEOUT_US)` (3.7 ms cap), as `src/hwtest/ultrasonic.cpp` does.
  - Desk test 4 (`tests/results/2026-11-27_ultrasonic.csv`): a 3 cm cube looks 7–9 cm wide at 8–14 cm, and a 16 cm flat object looks ~23 cm wide at 10 cm. Readings at an object's edges come out up to ~5 cm too long, and single stray far echoes (an arm, the room) happen. Thresholds are in `cfg::SCAN_*`.
  - On the robot, driving (`tests/results/2026-12-09_cube_scan.csv`): a cube ~11.5 cm away (deposit centre) looks ~8.5 cm wide, and its echo can come back only every other reading. A box ~20 cm away looked only ~14 cm wide, so subtracting the whole beam widening made it a "cube". A cube can be anywhere in the deposit, up to ~20 cm from the sensor (Munad), and past 22 cm nothing is a cube. Far cubes look wide mostly because of their edge readings (2–4 cm long), while a box's flat face reads the same distance all along, so the cube test uses the CORE width (readings within 3 cm of the distance): at most 11.0 cm at 12 cm, 11.8 cm at 20 cm. A cube turned ~45° at the far edge can send no echo at all (3 runs on 9 Dec), or a single echo per pass (10 Dec, `tests/results/2026-12-10_cube_scan_lineup.csv`). Stray lone echoes at 15–25 cm come about once every 3 m of following, so one echo alone cannot count as a cube; software cannot fix that from one pass. Scattered echoes start a FAINT object (3 within 8 readings). Square cubes at 17–19 cm are found every time (10 Dec), so the sensor's height and reach are fine.
  - Tilted cubes (17 Dec, at 10 cm; the test is in `docs/experiments/2026-12-17_ultrasonic_tilt_test.patch`): one pass can't tell a tilt up to 20° from a straight cube; at 30° only 1–5 echoes at PWM 120 and the middle seen ~6 cm off; near 45° no echo at all.
  - The gripper jaws' middle is ~8 cm behind the ultrasonic's middle, the point between its two eyes (Munad, 9 Dec 2026; `robot_design.h` says 7; 6 on 15 Dec, 8, 7, 6, then 8 again on 16 Dec, AlHaitham: with 6 the robot stopped short of the cube): `cfg::GRIP_BEHIND_US_CM`. The cube is only known once it has passed, so after a CUBE `hw_robot` drives back or forward until the jaws are level with the cube's middle (`src/core/align.h`, key `j`). The line-up uses plain PWM, not the wheel speed control, so it doesn't teach the line-following trims wrong values.
  - Sensor ports 5–8 are on the "MegaPi Shield for RJ25", stacked on the MegaPi's left grey/red/yellow (GND/5V/SIG) pin rows. Port-to-pin table: `cfg::MEGAPI_PORT_PIN1/2`.
  - Colour sensor on the arm: Makeblock Me Color Sensor V1.0 = ROHM BH1745 (R, G, B, clear), I2C 0x38, on port 8 of the shield until 9 Dec 2026, then unplugged. On 10 Dec Munad plugged it into port 5 (the closest to the gripper it rides on), but port 5 has no I2C, so it could not answer there; then ports 5 and 7 were swapped: colour sensor on port 7, line follower on port 5 (it worked there in the 1 Dec desk test; port 5 is fine for plain inputs, not for the ultrasonic). The IMU did not answer on port 5 either (9 Dec); it is on port 8 since 10 Dec. Port pin 1 (port 7: 64) HIGH = white LEDs on; pin 2 (65) LOW = sensor powered. Needs a port with a white (I2C) patch: 6, 7 or 8. Desk test: `hw_color`. (Munad chose to do the colour sensor before the line follower.)
  - Pick (10 Dec): `hw_robot` reaches the arm out until the colour sensor sees a cube colour, goes `cfg::PICK_EXTRA_CM` farther (3.8 cm, called 6.5 until the arm was measured; the sensor is ~3.5 cm ahead of the jaws' middle along the arm since it was moved on 16 Dec; even if the second look loses the colour; if it never sees one, the jaws close where the arm ends. The same day the retracted arm moved 3.4 cm farther into the robot, same rack, so every arm distance from 0 grew by 3.4 cm; 95 pulses per cm, measured by AlHaitham 17 Dec; arm in, the colour sensor sticks out 6 cm farther than the ultrasonic), closes the jaws and pulls the arm in (`src/core/pick.h`; key 0 = now, P = after each line-up). The jaws have no sensor: `hw_robot` counts how far they are closed (ms, 0 = open, `cfg::GRIP_TRAVEL_MS` = 2.0 s = closed since the 16 Dec hardware change, 2.7 before, taken as closed at start-up since 15 Dec) and never opens them past that (10 Dec, every pick opened them 3 s even when open). The pick starts and ends with the arm 30 pulses out (`ARM_IN_STOP_PULSES` + `PICK_LIMIT_MARGIN`), never at the inner end. Cube colours are the nearest of the 30 Nov fingerprints r, g, b = R/C, G/C, B/C (`src/core/color_id.h`, `cfg::COLOR_REF_*`), read with the LED method since 10 Dec: gain x16, LEDs switched on/off after every measurement, on minus off (room light cancels). Why: the sensor reads the cube from ~3-4 cm (Munad), where with the LEDs always on yellow was seen but blue was not. With nothing in front, the LED light still comes back from what is behind (as much as from a cube), and a cube in front HIDES that background, so subtracting it lost blue (10 Dec evening). Since then each reading is fitted as part background (taken at the start of the reach, or of C live) + a cube colour (`colorid::classifyMix`, limits `cfg::COLOR_MAX_MIX_ERR`, `COLOR_MIN_MIX_RATIO`, `COLOR_MIN_CUBE_C`, set on that log).
  - Side search (17 Dec, AlHaitham, the standard start of every pick after a cube stop; `src/core/side_search.h`, `cfg::SIDE_*`): the ultrasonic puts a tilted cube in the wrong place, so the robot drives 2–6 cm past it while jaws and arm go out, then slowly back reading the colour; the moment the strength stops rising, the arm goes out and the wheels correct the last cm. Cubes farther than ~15 cm from the ultrasonic are out of the arm's reach. Works on the robot; calibration may follow. A cube heard nearer than 8 cm (`cfg::CLOSE_CUBE_CM`) is level with the gripper and the drive past pushed it, so the robot first backs up, turns right on the spot until the arm points at it, runs the same search along that heading, and after the pick drives back and turns back to the line (`src/core/close_cube.h`; AlHaitham, 17 Dec; not tested on the robot yet). The ultrasonic's face is 7 cm left of the axle's middle (`cfg::US_LEFT_OF_AXLE_CM`, AlHaitham 18 Dec). For a close cube the colour background is measured before the turn, arm 130 pulses out, away from the cube. Since the evening of 17 Dec cubes are 3.5 cm farther along than the scan says (`cfg::SCAN_CUBE_LATER_CM`), and the ultrasonic hears an echo at 9-10 cm on nearly every reading (cause unknown), which hides cubes farther than that.
  - MPU-6050 accelerometer/gyro at 0x68, DLPF_CFG = 3 (44 Hz).
  - Camera shutter.
- Communications: Makeblock dual-mode Bluetooth module in the MegaPi's onboard wireless socket, on `Serial3` at 115200 (confirmed in desk test 1, `hw_link`).
  - While no phone or laptop is connected, the module answers everything the MegaPi sends with `+ERROR01`, so code must never echo unknown Bluetooth bytes back to Bluetooth.
  - Phones and laptops connect over BLE, not classic Bluetooth: the device is `Makeblock_LE…`, with a custom profile of service `0000ffe1-…`, read (notify) `0000ffe2-…` and write `0000ffe3-…` (all `-0000-1000-8000-00805f9b34fb`). On Android, use Serial Bluetooth Terminal and long-press the device to set the custom profile.
  - MegaPi USB is COM8 on Munad's PC (CH340). COM3 is the PC's Intel port, never the board.
  - Still to do for step 3: measure the STOP round-trip time from the phone (plan: under 0.5 s).
  - HMI protocol v1 (frozen 1 Dec 2026 with the HMI teammate): `docs/hmi_protocol.md`. Firmware side: `src/core/protocol.h` (frames), `src/core/mission.h` (states), `src/comm.cpp`; reference laptop client `tools/hmi_client.py` (Python, bleak), which also measures the STOP time. The governor's HMI is the web page `tools/hmi/index.html` (Edge/Chrome, Web Bluetooth); `hw_robot` runs the auto-test from its frames (first complete run over Bluetooth 16 Dec, 31.2 s).
- The robot size is not final. Every mechanical dimension (body, wheels, arm, sensor positions) is a TBD value in `include/robot_design.h`. The mechanical teammate owns that file; `config.h` includes it, so the values are still `cfg::`. `test/test_robot_design` checks them against the limits below, and `docs/mechanical_interface.md` explains them to the teammate. The arm numbers refer to the grip point (the middle of the jaws).
  - Limits: width ≤ 16 cm and turn radius ≤ 12.5 cm, which gives ≤ 9.6 cm from the axle at 16 cm width.
  - These limits include the retracted arm and anything sticking out.
  - Arm reach from the robot's side: the deposit cube centre is 20 cm from the colony line, so reach ≥ 20 − W/2; the zone centre is 17.5 cm from the line.

## Rules that affect the code (CDC v1.1)
Auto-test scenario:
- Fetch the water cube (blue) and place it in Habitat in under 2 minutes. It is the only object on the mat.
- We choose the start position: x = 31.25 cm for now, provisional (the plan said 47.5).

During a match:
- Stay at most 20 s inside a deposit.
- Stop in under 3 s on an emergency-stop command, and wait for an explicit resume.
- Touching the outer boundary line counts as leaving the field, and the robot must then trigger its own emergency stop.
- Never enter the opponent's colony or a deposit occupied by the other robot.
- Report the detected resource, the picked resource, the target zone and the robot state to the governor (Bluetooth).

## Architecture rules
1. **All tunable numbers go in `include/config.h`** (namespace `cfg`). Mechanical dimensions go in `include/robot_design.h`, which `config.h` includes. No magic numbers in modules.
2. **The HAL is the only code that touches hardware.**
   - `hal.h` declares the hardware functions.
   - `hal_megapi.cpp` implements them on the robot, and `hal_sim.cpp` implements them on the PC (link-time substitution).
   - Modules never include Makeblock or Arduino headers directly.
3. **Everything is non-blocking.** Each module has `init()` and `update(now)`. No `delay()` and no waiting loops in the main loop.
4. **SAFETY is the only module that writes motor PWM** (`safety::actuatorsApply()`). Other modules only request outputs.
5. **Pure logic lives in `src/core/`**, with no Arduino includes, so it compiles and is tested on the PC.
6. **SRAM is tight.** No `String`, no `new`/`malloc`, constant strings inside `F("...")`, and fixed-size buffers.

## Modules (21)
CFG, HAL, DIAG · COMM, MISSION, SAFETY · IMU, ODOM, DRIVE, LINE, NAV, SCAN, COLOR · ARM, GRIP, MANIP · WORLD, STRAT, TASK, AUTOTEST, RECOVERY

Robot behaviour:
1. It follows the colony line and the ultrasonic detects cubes.
2. The arm reaches the cube and the colour sensor reads it. The robot remembers which deposit types it has seen.
3. It spins 180° and places the cube in the matching zone.

The turn spots, zones and deposits are listed in `config.h` (team frame, cm).

## Position estimate (see the fusion section of the plan)
Position along the track uses a two-state filter (speed and accelerometer bias):
- the accelerometer predicts and the encoders correct;
- a slip gate rejects encoder readings that disagree too much;
- the speed is reset to zero when the robot is stopped (ZUPT).

Heading uses the gyro, pulled gently back towards the line (β ≈ 0.01), and re-learns the gyro bias when stopped (α ≈ 0.02).

Write equations in docs as LaTeX display blocks.

## Test levels and integration
- **L2 desk tests on real hardware come first** (see PRIORITY above), then **L3** on the assembled robot.
- **L0** PC unit tests only for the pure maths.
- **L1** simulation is deferred.
- Integration still follows the order I0–I9 from the plan, but skip the simulation parts for now.

## Deadlines
| Milestone | Date |
| --- | --- |
| Autonomous test working | 11 Dec 2026 |
| Code freeze | 14 Dec 2026 |
| Final dossier | 18 Dec 2026 |
| Audits | 8 Jan 2027 |
| Competition, Toulouse | 12–13 Jan 2027 |
