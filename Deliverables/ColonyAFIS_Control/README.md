# ColonyAFIS Control

The engineering profile runs navigation in the Mac Governor. The supervised Webots profile runs the same navigation on the robot-side controller and uses the Governor for launch, emergency stop, resume and telemetry. It models the proposed competition architecture. The project's physical Bluetooth adapter and production MegaPi firmware still need reconciliation with Tony and Zeyad.

## Open from Finder

Double-click **ColonyAFIS.app** or **Open Robot Comparison.command**. Start in **Simulation** and choose an experiment on the **Test bench**. See the [console guide](Robot-Console.md) for module states, settings and history. For USB checks, read the [commissioning guide](Commissioning.md).

### Original terminal menu

The keyboard shortcuts below apply to `./Open\ Robot\ Comparison.command --terminal`.

- **Open Robot Comparison.command** compares two 0.7-second A4 tests in Webots and on the MegaPi over USB. Choose **1 / 2** for straight drive, **3 / 4** for line following, or **5** for the latest results side by side. **6** opens the full Webots delivery rehearsal.
- For a physical trial, use a 10 mm black stripe along the long axis of the paper. Point the ball end along it with clear travel ahead, switch on motor power, and close other serial monitors. Start the line trial with S2 (left eye) on black and S1 on white. Type **RUN** when positioned. The launcher checks the firmware and asks the board to stop after the short trial. **Ctrl+C** can interrupt a run. Keep the motor power switch within reach.
- Both short tests request 140 with speed feedback. The line trial uses left-eye preset 1. The USB launcher restores the prior steering, time and speed-control settings. Mark the axle midpoint before and after the run to measure its change in sideways position relative to the stripe. Enter a negative value for rightward drift. For the physical line trial, the reported time and edge percentage cover the firmware's following phase.
- Results are saved in `../../Codes/Test/logs/comparison/`. Forward wheel travel is shown in encoder ticks. The simulation converts wheel angle using 8 pulses per motor turn and a 46.67 gearbox ratio, assumes equal external gear sizes and uses the team's floor readings of 490 left and 420 right pulses/s at PWM 140. The two simulated eyes sample a 10 mm stripe, 120 mm ahead of the axle, 13 mm to the right, with 10 mm eye spacing. These are starting estimates. The Webots line trial compiles the portable line-steering code from `../../Codes/Test` with the Mac C++ compiler. The USB trial uses the firmware installed on the board, whose build can differ. Physical D2 delivery uses the separate usb_delivery image and a measured hardware profile.

- **Open Simulation.command** opens the 12 December chassis in Webots R2025b and automatically rehearses one Water delivery from D2 to Habitat. The scene uses a fixed camera so the wheels and chassis move across the arena. Wait for the southward approach, the turn to face D2, then the left-hand pickup. A successful finish leaves the blue cube in Habitat and both jaws retracted with the rack. Click the 3D view and press **Space** to stop. After a stop or finish, **N** reloads the scene for another attempt.
- For a competition-style operator start, run `./Open\ Simulation.command --governor`. Wait for **Idle** in the Governor and click **Start**. Emergency Stop latches. Relaunch the rehearsal to restore its surveyed placement after a stop. For a bench drive, use `--manual`, click the 3D view and hold **WASD** or the arrow keys. **E/R** extends or retracts the rack and **C/O** closes or opens the jaws.
- **Open Physical Robot.command** opens the Governor in robot supervision mode over a paired macOS serial device. On first use, enter the robot’s outgoing `/dev/cu.*` path, the baud rate confirmed by the firmware team, and the agreed placement. The launcher saves these in your macOS Application Support folder. It opens directly with those settings on later runs. Run `./Open\ Governor.command` only when you want to choose the Governor arguments yourself.

To change the saved physical connection settings, run `./Open\ Physical\ Robot.command --configure` from the VS Code terminal. The physical launcher leaves **Start** to the operator. The physical launcher needs firmware that supports the agreed supervision protocol over serial. The team still needs to verify the physical Bluetooth link and make a separate adapter if the radio exposes BLE services instead of a serial device.


## December competition rehearsal

See [current results and limits](reports/Verification.md) and [commissioning](Commissioning.md). The aligned-head rehearsal assumes a working IMU. Choose P for the reported offset, S for stationary pickup and E for an empty deposit. The start mark is (143, 440) mm facing south. P5 line, P6 sonar, P7 colour, P8 intended IMU. Do not follow historical wiring below.

## Historical rehearsal and earlier match records

The 8 December build has a transverse encoder motor and visible spur gears, a six-cell battery holder on the recessed deck, and a wider wheel track. The model uses 64 mm tyres and a 128 mm tread-centre track as photo-based estimates. It carries forward the earlier left-facing sonar and pair of pivoting padded jaws with **72 mm maximum travel** for the rehearsal. See the [8 December hardware reference](As-built-2026-12-08.md) for what the photos establish and what remains provisional.

The starting axle is at (218, 490) mm, facing south. This is a surveyed north-colony exercise. Wheel encoders and a gyro guide the approach. The robot leaves the guide stripe 200 mm from the deposit centerline and scans D2 with its axle about 133 mm from the deposit centerline. The left sonar measures two edges and range. The gripper camera confirms blue, jaw feedback checks the grasp, and the camera checks for Water again at the destination and after release. The simulated cube moves through contact with the pads. An independent observer checks its final position. The line camera is available for telemetry. This route uses odometry between the surveyed start and sonar detection.

### What the team can run today

| Item | Evidence | Next competition check |
|---|---|---|
| One Water delivery | On the December chassis, centered and shifted D2 cubes reached Habitat. Empty D2 and a red cube stopped the routine. The Governor exercised Start and emergency stop. | Repeat with the assembled rack and a real cube. Record final cube position, maximum extension, any contact and elapsed time. |
| Colour sensing | The team reported distinguishing card colours around 4 cm using ambient subtraction. | Check the black border, colour under the mounted gripper, a held cube and a clean release under venue lighting. |
| Motion and operator link | Team firmware `dev` at `794042a` includes encoder speed control, line following and a rack-motor test. The operator subsequently swapped the drive leads to match the hw_robot slot assignment (1 left, 2 right). Slot 3 drives the gripper assembly and RJ25 port 7 is the line follower. | Verify direction and measured A4 drift after the swap. Repeat the USB start, stop and link-loss checks on the assembled robot with its measured hardware profile. |
| Full match | The earlier robot has a two-robot referee, scoring, match clock, and interruption exercises. Its recorded runs include contested-deposit failures. | Port the December geometry, shorter reach and mounted-sensor navigation into the full match. Repeat each side, blocked deposits, occupied construction zones, boundary correction and stop/recovery. |
| Starting configuration | This rehearsal fixes the surveyed placement and one Water cube in D2. | Confirm permissible placement with the written organizer reply and reproduce the marked start. Measure loaded wheel travel and track, both jaw-center positions relative to the axle, and sonar-to-jaw offset before tuning paths. |

During the venue test window, first check power, rack home, wheel direction and stop over the actual link. Then run one timed Water-to-Habitat cycle at venue lighting. After a clean release, repeat with an offset cube and another cube already in the zone. Keep the existing rules, referee and match records below as evidence for the earlier robot.

Run `python verification/december.py` in the ROBAFIS environment to repeat the six checks in isolated worlds. Use `--case stop` for the Governor stop case alone. The observer checks that the cube lies inside Habitat with clearance and stays there after the rack retracts. The clocks and dimensions here are simulation results. The [3 December minutes](../../Documentation/01_Meeting_Minutes/2026-12-03_Minutes.md) record the physical work completed and the next arena tests.

## Governor, prototype measurements and battery interruption

Run `./Open\ Simulation.command --legacy` from the terminal to open the original autonomous Water-to-Habitat world and its Governor. In Webots press **Play** if needed. Wait until the Governor shows **Idle**, then click **Start**. The first ten simulated seconds cover settling, gyro bias measurement, finding both stripe edges, aligning the axle and turning to follow the stripe. In the official self-test look for blue Water, a pickup, release at Habitat and the controller's completion notification. For independent verification use the timed terminal self-test.

In VS Code open the **ColonyAFIS_Control** folder and activate the existing Conda environment. Start each recording with a fresh filename.

```sh
conda activate ROBAFIS
python trial.py self-test
./Open\ Simulation.command --match
python trial.py link
python trial.py match --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --power-loss drive --capture /tmp/colony-battery.jsonl --output /tmp/colony-battery.json
python trial.py replay --recording /tmp/colony-battery.jsonl --output /tmp/colony-battery-replay.json
```

The match launcher prints its run directory. **governor.jsonl** is the Governor record and **project/match-result.json** is the separate referee result. Use **Deposits and construction** for the latest identified resource, source and age for each deposit, inferred deliveries by ingredient and recipe progress. The main view shows field location, current mission, last territory observation, stop evidence and the robot clock. The venue referee's clock governs the actual match. **Sensors and actuators** shows raw feedback and commands. A document or replay can report model estimates and adjudicated outcomes independently of the live robot.

For the battery rehearsal, replace `drive` with `carry` or `release` and use fresh file names. The observer restarts only the robot controller. The simulated opponent and referee remain active. The simulator removes motor torque for a four-second outage. The modeled wheel damping and rack/jaw friction and stops have yet to be characterized on the prototype. The simulation uses an atomic local endpoint checkpoint for match progress. Real firmware persistence, passive mechanism behavior, and boot-time inhibition need bench evidence. The simulator can hold for ambiguous cargo. It does not take referee cargo or position as robot input. Dark RGB requires independently supported card presence to indicate Collapse. The current mounted-sensor design still needs that evidence. Low-battery warnings require an explicit endpoint report.

### Match maintenance procedure

1. Request **Emergency stop** before physical intervention. With a failed link, the local request appears in the event log. Transmission, acknowledgment and stationary evidence appear as separate states. Have the maintainer verify the robot is stationary at the field. In the Governor click **Log maintenance** when that physical observation has been made.
2. The maintainer uses authorized AA/LR6 1.5 V cells and tools and follows the referee's decision on relocation and cargo. CDC pp. 15–16 specify colony return for entering an occupied deposit, occupying two deposits, exceeding the deposit dwell limit, entering the other colony and coming into contact with the opposing robot. The dwell violation also requires the uncollected resource to be returned to its deposit. CDC pp. 17–19 cover battery replacement and the under-two-minute target for power maintenance. Regulations p. 12 penalizes maintenance without a prior emergency-stop request. Confirm the referee's procedure for a flat battery by itself, cargo during a power failure, accepted spares and match-clock treatment.
3. For an authorized y-first return, place the axle midpoint 390 mm from the west outer edge and 145 mm inside the north outer edge, facing the resources. Mirror from east and south for the opposite team. Verify the whole robot is in its colony. Check boot identity, fresh stationary telemetry, cargo and rack status and time remaining. Confirm placement and click **Resume** only when the Governor enables it. The robot reacquires the stripe before manipulating a cube. First check with the team whether the proposed recovery path matches the production firmware and event procedure.

### Recover when the along-stripe position is unknown

After authorized return, use **Find position & resume** when the endpoint has calibrated rear border sensing. With your colony north-up, place the empty robot in the clear gap between Recycling and Industry, axle 340–380 mm left of field centre. Face the shared area with the front sensor 20–65 mm inside grey, with the rack stowed. Rotate the setup for the opposite colony. Confirm the turn and the stripe toward the nearby outer edge are clear.

The front sensor finds the colony stripe. The robot pivots 35 mm inside the colony, then backs parallel to the stripe while a rear optical spot reads the clear floor on the shared side. The inner edge of the printed perimeter fixes the along-stripe coordinate. The robot drives back in toward the colony before publishing its pose and handing control to the match strategy. The rack stays stowed and recovery uses no resource colours, cube positions, or construction areas. An unavailable or initially dark rear reading, loss of stripe, or expiry of the reverse travel limit stops the robot with **Position unknown**.

The Webots robot models a rear optical spot 105 mm behind the axle and 70 mm to the right of the axle. Real endpoints must advertise this capability only when the sensor and its detection/stopping margins have been measured on the assembled robot. Endpoints without that capability keep the surveyed placement and explicit **Resume** workflow.

**Standalone engineering panel trials** use a separate localization method. Use this after an authorized relocation, when the robot's colony and rough orientation are known. In the grey-side setup, face the shared area with the forward line sensor roughly 20–65 mm inside the stripe on grey. For an on-stripe engineering rehearsal, align the axle with the stripe, with the rack toward the robot's own colony. Use a clear central corridor with the axle from 170 mm left to 270 mm right of field centre in the north colony frame, rotated 180° for south. The entire scan, turn and return path must be clear of traffic and deposited cubes. The on-stripe trial is an experiment and confers no competition placement permission.

The line sensor establishes the boundary reference. Wheel encoders and gyro guide a slow pass along the printed building markings with the rack stowed. The colour sensor must see both station borders, their expected spacing and the complete ordered pattern of coloured squares with the expected widths and spacing. This identifies a building and sets the along-stripe coordinate. A partial pattern leaves the position unknown and the robot stops after at most 250 mm of scanning. The observer moves the robot and measures the error separately. The endpoint receives neither the displacement nor the surveyed coordinates. Search begins on explicit operator request. Arbitrary facing direction, the opposite colony and silent mid-drive displacement are outside the demonstrated recovery envelope.

From the project folder, run:

```sh
conda activate ROBAFIS
python trial.py find-position --return-on-stripe --return-x-mm 230
python trial.py find-position --return-x-mm -10
python trial.py find-position --placement south-y-first
python trial.py find-position-ambiguous --return-on-stripe
python trial.py find-position --return-on-stripe --return-x-mm 230 --perturb --seed 2026
python trial.py match --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --power-loss drive --find-on-return --border-d2 empty
python trial.py match --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --power-loss drive --find-on-return --border-d2 shifted
```

The focused north-side Webots power-cut trials passed with D2 empty and with its cube shifted 65 mm along the field and 35 mm across it. Axle position error at handoff was about 0.37 mm in each trial. The axle stayed over 104 mm from the inner perimeter at closest approach, both prior Industry cubes stayed in place, and the robot retained its delivery count when it returned to match strategy. The local link rehearsal also covers missing and obscured border readings.

In Webots, the observer measured a 483.3 mm sideways move in the first trial. The robot identified Farm with 1.6 mm axle position error and delivered Water to Habitat. Industry and mirrored Farm trials delivered with 1.9 and 2.0 mm error at recognition. The perturbed Farm trial also delivered. The ambiguous 353.2 mm move produced **Position unknown** with zero extension commanded. In the previous panel-based match rehearsal, the robot retained one delivery, identified Industry and confirmed the stripe before returning to strategy control. The referee subsequently stopped it for entering occupied D2. The full match remains unqualified. See `verification/trials.json` under `station_recovery` for observations and earlier failed routes.

First physical check for fixed-border recovery: with actuator outputs disabled, hand-roll the assembled robot backwards along the actual stripe. Record rear reflectance, axle position, and the clearance to the perimeter at detection on both mirrored sides. Use the measured lookahead and stop distance to validate the reverse limit before advertising automatic recovery.

For the engineering panel trial, with drive motors disabled, rack stowed and sensors at operating height, move the assembled robot by hand across an empty Farm panel and then Industry on the actual print. Record RGB and encoder readings at both black borders and every coloured square. Repeat with a partial panel. Check that both complete patterns identify correctly and the partial pattern remains unknown before allowing powered recovery. Sensor height, wheel slip, actual print, lighting, obstacles and production firmware all affect transfer to the robot.

### Results for this revision

- **Self-test**. The installed nominal run delivered Water to Habitat in 27.840 simulated seconds. The baseline was 27.904 seconds. The observer measured 9.888 seconds of deposit dwell and 33.3 mm of starting clearance to the stripe, down from 42.3 mm. The nominal mirrored run also passed. With seed-2026 perturbations the mirrored robot lost the stripe while carrying. The 226 mm wheel-span experiment stopped on gyro/encoder disagreement in its first turn.
- **Battery recovery**. The drive interruption at robot-clock 28.896 s followed one referee-confirmed delivery. The controller returned with a fresh boot after about 4.05 simulated seconds. It reported stationary at 33.136 s, accepted deliberate Resume after the surveyed relocation, and retained the first delivery count. The referee saw further deliveries before the robot was stopped for entering occupied D1. Carry and release interruptions stayed stopped with cargo needing reconciliation. A near-expiry checkpoint and a truncated checkpoint were also exercised in local tests.
- **Standard match**. The original seed-2026 run produced an occupied-D3 stop. With the revised deck, the same hidden setup delivered to Ferme and Industrie before a gyro/encoder disagreement stopped the primary robot. The opponent was stopped for spanning two deposits. The acceptance result is still a failure.
- **Identification and Governor**. The horizontal indicator returned Alert. A vertical indicator also returned Alert in the simulated lighting, so the vertical rejection case failed. Local inputs exercised all five card colours, overlapping red and yellow meanings, and unsupported dark readings. Both launch modes reached Idle. The installed Tk interface was exercised at 780 × 680 using injected collection, offline and recovery states. Reported stop acknowledgment and stationary evidence appeared as distinct events.
- **Regression and replay**. 107 strategy tests and 84 separate judge tests passed. TCP and serial pseudo-terminal tests passed. The largest observed frame in the final drive interruption replay was 1,930 of 2,048 bytes, including the newline. Replay accepted successful, interrupted, failed and older recordings. Individual motion and fault checks and their timing are in **verification/trials.json**, under `prototype_governor_and_power_recovery`.

### Prototype geometry

| Datum | Photo evidence | Webots treatment |
| --- | --- | --- |
| Deck width | IMG_4550, near edge on printed 0, far edge about 13.2 cm | 132 mm mesh, collision and footprint |
| Deck length | IMG_4551 and 4552, 150 mm ruler span plus about 35 mm beyond printed 0 or 15 depending on orientation | 185 mm mesh and collision, preserving the model's rear edge relative to the axle |
| Wheel overhang | IMG_4554, grey edge about 15.0 cm, one tyre outer face about 10.3 cm | About 47 mm on the photographed side. Nominal track stays 154 mm centre-to-centre, 170 mm outside. `python trial.py self-test --wide-track` exercises the inferred symmetric 226 mm outside, 210 mm centre track. This geometry needs a new turn calibration and remains experimental. |
| Deck top | IMG_4555, table around extrapolated 15.5 cm, near top edge around 8.6–8.9 cm | Roughly 65–70 mm from the photo, subject to perspective. The model still uses 58 mm nominal deck top and 8 mm thickness pending the assembled height and mount measurements. |

Use printed ruler graduations and subtract the two endpoint readings. First measure both outside tyre faces through the axle, each tyre width and both deck-edge-to-tyre overhangs. Then measure loaded travel over several turns, axle-to-deck ends, floor-to-deck and caster contact, floor-to-sensor and rack/jaw heights, both rack endpoints, open and closed jaw envelopes, held cube and sonar-to-jaw positions. Identify the actual inertial module and its mounted axes. Verify clearance and tracking with a carried cube. Obtain the as-built CAD revision and confirm MegaPi, radio, driver, firmware and USB/Bluetooth interface with Tony and Zeyad. First powered check uses fresh stationary telemetry with drive disabled, then a deliberate stop, physical power interruption and explicit recovery on a stable support. Time an authorized cell swap separately from the simulator timing.


## Competition rehearsal on Alfred's Mac

Open this folder in VS Code and select the ROBAFIS Conda interpreter. The checked runtime is Python 3.12.16 with Webots R2025b. Run these from the integrated terminal with the environment active.

```bash
conda activate ROBAFIS
python trial.py self-test
python trial.py link
python trial.py resume-return
python trial.py resume-carry
python trial.py match --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --output /tmp/colony-match.json
python trial.py match --rehearse-return --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --output /tmp/colony-match-return.json
```

Use **self-test** for the original 3D checkout. Use **link** to run TCP and macOS pseudo-terminal tests with the actual parser and pySerial adapter. Use **resume-return** to exercise E-stop after the first delivery, replacement at the surveyed start by the test supervisor, a separate Resume, and reacquisition without a new match. Use **resume-carry** to interrupt during loaded travel with the robot left in place. With **match --rehearse-return** the referee and opponent keep running through the return, and the report checks that the first delivery survives and that navigation resumes. **rehearsal_completed** means the referee reached the match end. **recovery_passed** reports the intervention check. A failed match acceptance still writes the result and exits with code 1. The acceptance checks include confirmed deliveries and a build, no modeled rule violation, and no early endpoint stop.

Select the recovery convention before launch. The Governor asks the operator to confirm the agreed placement procedure. The return convention requires a stowed rack and clear cargo evidence. The maintainer supplies the absolute return pose. The Governor explains additional blocks such as an expired match or a fault that prevents in-place recovery. A supervisor's relocation acknowledgment is used only in the automated test. It carries no pose or referee data into navigation.

For an interactive two-robot match, generate a fresh world:

```bash
python trial.py match --seed 2026 --stability 71 --layout MATERIAL,WATER,ENERGY --visual-directory /tmp/colony-match-demo
./Open\ Governor.command --supervised --self-test y-first --record /tmp/colony-match-demo-link.jsonl
```

Open **/tmp/colony-match-demo/worlds/trial.wbt** from Finder or Webots. Press **Play**, wait for **Idle** with fresh telemetry, and click **Start**. Expect **Settling**, stripe search, axle alignment and a heading change in the opening ten seconds. The opponent starts automatically. The referee clock starts at the primary robot's accepted start in this rehearsal and keeps running through stops. The venue referee's clock has authority. At match end Webots pauses and the separate score appears in **/tmp/colony-match-demo/match-result.json**. Close the recording Governor to finish the log. Use a fresh directory and a fresh recording name for subsequent matches. Use the engineering profile below for repeated **Reset simulation → Start** without relaunching the Governor. A new supervised endpoint boot that interrupts a session requires reconciliation.

Run **python trial.py replay --recording /tmp/colony-match-demo-link.jsonl** to validate the recorded frames and list timestamps for changes in command, endpoint state and mission phase. Use a completed recording for replay. After saving changes to the autonomous robot code, regenerate the trial world to copy the current controller. VS Code edits to the engineering navigation are picked up at the next engineering Start as before.

Use `python trial.py standard --seed 2026 --stability 71 --policy greedy` and repeat with `--policy rule` to compare the existing strategy engine policies against the same balanced opponent. This comparison uses the strategy timing model. The two robot controllers in the 3D world run the sensor-driven policy in `colony/match.py`.

### Verification on 30 November 2026

| Trial | Observed result |
| --- | --- |
| Original engineering baseline and installed self-test | Water delivered to Habitat in 27.904 s before this update and 27.936 s on the installed check. The independent observer measured 9.92 s deposit occupancy and about 97 mm minimum modeled clearance from the outer outline. |
| Motion and fault campaign | 22 of 22 expected outcomes, including mirrored placement, two starting depths, an ambiguous return, missing and wrong-colour cubes, release sensing, line loss and stopped telemetry. In-place loaded Resume and surveyed return both completed. |
| Connection and cold launch | TCP and pySerial pseudo-terminal exchanges passed. The test's populated supervised frame measured 1,555 of 2,048 allowed bytes. Incomplete or missing replies triggered the local stop in about 0.25 s on the Mac. The macOS launcher and Webots reached Idle from a fresh launch, and replay accepted 15 logged frames. |
| Standard 3D match with planned maintenance, seed 2026 | In the stripe-recentering trial the maintainer returned the robot after the first delivery. Explicit Resume preserved that delivery, and the referee ultimately recorded seven deposits across all three resource colours, a Farm and an Industry. The robot later entered D3 while occupied, so the match failed acceptance. No outer boundary was touched in that trial. |
| Wider 3D match campaign | The mirrored six-minute and 12-minute workloads ran to the referee clock. The captured failures include off-centre line reacquisition, reaching the rack limit, contested deposits, and late dwell violations after a stop. See each generation's trace in **verification/trials.json**. |
| Strategy-only | 107 root regressions and 84 separate judge/simulator checks passed, with the latter using an isolated database. At seed 2026 the greedy policy scored 31–27 and the rules-based policy 31–21 against the balanced opponent. The 720 s comparison at seed 2027 and stability 40 scored 39–33. Strategy scoring uses the engine's assumptions. |

The full 3D match acceptance is still open. The current layout allows the stowed gripper to enter a target deposit during the approach turn before the right-facing sonar can provide reliable occupancy evidence. Verify that blind interval with an obstacle on the printed arena, then change the approach or the permitted sensor placement with the team. The fully autonomous MegaPi port and radio protocol need the agreed firmware, exact radio and drivers, and physical timing, geometry and sensor measurements.

### What each rehearsal verifies

| Requirement | Simulation evidence and open work |
| --- | --- |
| CDC pp. 14, 16–17. Start in own colony, official self-test in under 120 s. | North and mirrored south y-first tests. The north reference is 390 mm from west and 145 mm inward from north. The south reference is 390 mm from east and 145 mm inward from south, pointing toward deposits. Survey the full outline on the physical arena before using either location. |
| CDC pp. 15–18. Stop, wait for Resume and maintenance. | The simulated robot endpoint owns stop, actuator bounds, a 250 ms reply timeout, and stop latching. Its boot token and sequence match supervisory commands to the current endpoint. The HMI shows the stop request, endpoint report and stationary sensor evidence. The trials measure simulated and host-wall timestamps separately. A controller reboot requires reconciliation, with no durable production match store yet. |
| CDC pp. 9–16. Standard match, extraction, construction, stability and traffic. | The 3D referee uses cube position and approximate sampled footprints, tracks the match clock, uses the rules engine's recipes and stability tables, and can stop either robot on a modeled violation. The robot backs along the stripe with its gripper facing its own colony when crossing between pickup locations. The wide horizontal card supplies a sensor-observed position reference in the model. The official document depicts different indicator arrangements on pp. 6 and 13. Verify the supplied one at the venue. Referee placement and robot pose never feed navigation. Notification bonuses are provisional. Rule-specific maintenance after referee stops, time deductions, contested-deposit avoidance and stable handling across repeated builds still require work. |
| CDC p. 18, regulations art. 7.5 and 9.6. Maintenance and competition timing. | Rehearse battery recovery under two minutes and mechanical recovery under five. The 30-minute official test window should start with link/stop, field survey and radio, colour and traction, followed by the official timed self-test. Record the accepted intervention and match-clock policy with the team. The Webots match clock continues through stops. |
| CDC pp. 17–19 and Task 73/54. Physical link, model parameters and wiring. | The JSON protocol is a simulation contract. The local schedule lists Task 54 as Not started in its saved snapshot. Existing wiring assignments are proposals. The 18 November group recap records the mechanical substitutions clarification and retention of the specified reference components. Firmware revision, radio type, port assignments and hardware measurements remain to be verified. |

Before the event, save the Governor and robot revisions, installed software versions, approved placement and recovery policy, calibration values, batteries/spares and test logs together in the team's dossier. Confirm explicitly whether an automatic offboard actuator-command profile is allowed. The supervised profile used for these trials sends no wheel, rack or jaw commands from the Governor.

The 20 November work split assigns the Governor to Tony, robot-side supervision to Zeyad, motion and perception to Sam, strategy to Adam, mechanical integration to Abdel and Pierre, IVV to Badr, and dossier updates to Khalil and Munad. Alfred's Task 73 supplies the proposed port and data-exchange reference. The local workbook records Task 73 as Ongoing and Task 54 as Not started. A team revision or bench evidence can update these statuses.

**First bench check with Tony and Zeyad.** Record the MegaPi, radio and driver identifiers, the agreed protocol and the firmware revision. Pair the correct radio on the Mac and verify fresh stationary telemetry with drive disabled. Confirm that the robot host sees Start/E-stop/Resume state transitions on the agreed interface. Then elevate the drive wheels on a stable support and, with the team at the bench, test a low-speed start, E-stop, a genuine radio disconnect, and reconnect while stopped. Measure from the request to physical wheel rest with a common clock or video, capture the endpoint acknowledgement separately, and verify that reconnect alone never drives. Identify any drop in grip or unexpected rack motion before using the floor. Validate wiring and power against documentation for the exact installed components before connecting. Log each Task 54 row as **component · proposed port · observed port · procedure · expected result · observed result · conditions · tester**. The physical model parameter and floor calibration sequence below comes next.

The table below preserves the original Task 73 proposal. Use the [9 December bench wiring](As-built-2026-12-08.md#megapi-wiring-confirmed-on-9-december) for the four confirmed connections.

| Task 54 component | Task 73 proposal | Expected bench observation |
| --- | --- | --- |
| Left and right drive motors | Encoder slots 1 and 2 | Only the selected wheel moves. Its encoder sign agrees with marked forward travel. |
| Collector | Slot 3 encoder connector or 3A for verified two-wire variant | Rack begins in the expected direction, stops at measured limits, and holds under load. Confirm jaw actuation separately. |
| Line follower | RJ25 P6 | Log each raw channel separately across the real grey, black and white surfaces. |
| Ultrasonic | RJ25 P7 | Fixed targets give repeatable returns and a sweep distinguishes a cube from a wider obstacle. |
| Colour | P8 if compatible, I²C alternative | Repeated mounted-height readings distinguish the three resource colours and the applicable environment indicator. |
| Gyro and accelerometer | I²C if supported | Observe still baseline, yaw sign and heading on two measured turns, then log acceleration through stops. |
| Radio and battery | Radio header or P5 depending on radio; designated board power input | Verify module identity and actual transport, voltage under the expected load, local stop, and retained stopped state after reconnect. |

All observed ports, results, conditions and testers are pending the bench session. These candidates are taken from the Task 73 map. Record exact part numbers and manufacturer pin/power references before using them.

## Open in VS Code

Select **File → Open Folder** and open **Deliverables/ColonyAFIS_Control**. The workspace points to the **ROBAFIS** Conda environment on Alfred’s Mac. If you move to a different machine, create the environment with `conda env create -f environment.yml`, select it with **Python: Select Interpreter**, and update the Python path in **controllers/robot_link/runtime.ini**.

| File or folder | Purpose |
| --- | --- |
| `governor.py` | Laptop HMI and connection selection |
| `colony/navigation.py` | Shared, device-independent navigation and pickup logic |
| `colony/host.py` and `colony/protocol.py` | Governor state, Bluetooth serial or local transport, and packet validation |
| `colony/supervision.py` and `colony/match.py` | Local motion interlocks, recovery and sensor-driven match behavior |
| `controllers/trial_observer/` | Independent Webots observer and match scoring |
| `controllers/robot_link/` | Webots device adapter and interpreter setting |
| `worlds/` | The active Webots world and arena texture |

The previous prototypes and run logs are in **Deliverables/ColonyAFIS_SideScan**.

## Run the official self-test in Webots

From the VS Code terminal in this folder:

```bash
./Open\ Governor.command --self-test y-first
```

Open **worlds/self_test.wbt** in Webots. Press **Play**, wait for **Idle** and an enabled **Start**, then click **Start**. The whole robot is inside its grey colony at Start. The default y-first run measures gyro bias, drives straight toward the stripe, detects both edges, then uses encoder travel to bring the drive axle to the crossing. It pivots counterclockwise to face east with the gripper facing the resources and confirms stable tracking before scanning. It then scans the centre deposit. The subsequent blue reading identifies Water. A second blue reading after retraction supports pickup. The robot carries it along the stripe, makes a half-turn with the rack stowed, reacquires the stripe and releases over Habitat.

The **Mission** tab shows connection, update age, elapsed run time, current action, estimated pose and path, target region, resource evidence, territory state and timestamped events. The horizontal tick through the estimated axle is its provisional along-stripe uncertainty. The **Sensors and actuators** tab labels measurements, estimates and commands. **Sequence complete** is the controller's completion notification. The post-release colour reading supports release. The automated trial has a separate Webots referee which checks where the cube actually stopped.

For a second run, click **Reset simulation**, press **Play** if Webots pauses, wait for **Start** to enable and click it again. The same Governor stays open. Reset is available in Webots only.

For another placement, run `conda activate ROBAFIS` and generate a project in a new directory. Open the resulting `worlds/trial.wbt` and launch the Governor with the same placement name.

```bash
python trial.py self-test --placement observation --visual-directory /tmp/colonyafis-observation
./Open\ Governor.command --self-test observation
```

The placement choices specify where the maintainer places the **drive axle midpoint**. Measure from the **outer** arena edges with a ruler before Start. Use the printed stripe as a parallel reference and remove the ruler before the run. The CDC prescribes placement inside one's colony. These repeatable positions are project choices.

| Profile | North-up axle (x, y) and heading | Placement reference |
| --- | --- | --- |
| y-first (default) | (−0.260, +0.405) m, −90° | 390 mm from west edge, nominally 145 mm from north edge, facing the central deposits |
| west | (−0.260, +0.355) m, 0° | 390 mm from west edge, 195 mm from north edge, facing east |
| observation | (+0.430, +0.355) m, 180° | 220 mm from east edge, 195 mm from north edge, facing west |
| south | (+0.260, −0.355) m, 180° | 390 mm from east edge, 195 mm from south edge, facing west |

Retract the rack and check that tyres, jaws and body clear the grey-side edge of the stripe before Start. The simulated rack can move briefly at physics initialization, so the Governor enables Start only after Webots reports it stowed. The saved trials report separately the first physics sample and the minimum stripe clearance from Start through stationary calibration. The west and mirrored runs have approximately 21 mm modeled clearance before the first turn. The observation profile uses a longer staging drive. Its smallest measured outline margin is only about 3 mm in the perturbed trial, so the known west-side corridor offers more margin for the first physical rehearsal. The placement perturbation trials exercise offsets up to 2 mm in each axis and 0.23° in heading. For the y-first profile the start depth can vary in the tested corridor. Only the trial observer receives the true offset. The forward line sensor measures both stripe edges, which gives a y reference. The axle then advances to the crossing using the 150 mm sensor offset. The maintainer still supplies the x reference and heading. Elsewhere on grey, black station outlines can also produce stripe-like readings. Starting anywhere with unknown heading would require identifying a unique existing landmark or matching several observations to the field map before committing to a station. The supervised endpoint supports the bounded station search described above. General recovery from an arbitrary orientation remains unverified.

To reproduce the depth experiment, run `python trial.py self-test --placement y-first --entry-offset-mm 25` or use −25 (type the ASCII minus sign on the command line). The CDC specifies a start in the team's own colony (pp. 14, 16), and contact with the outer territorial line counts as out of bounds (p. 15). The internal stripe separates the team's colony from the shared exploration area. The trial observer checks boundary clearance, opponent-colony clearance, single-deposit occupancy and dwell time. A single-robot self-test cannot establish behavior in traffic during a standard match.

## Repeatable trials

Run `python trial.py self-test` from this folder with the **ROBAFIS** environment active. It launches Webots in an isolated project and uses the same Governor and robot adapter as the visual run. Use `--seed`, `--placement`, `--perturb`, and `--output /tmp/trial.json` to change or record the setup. Trials with `--perturb` vary placement, encoder scale, gyro readings, tire friction and actuator speed. `python trial.py --help` lists the delivery, stability and failure cases.

Run `python trial.py standard --seed 2026 --stability 71` to finish a six-minute seeded match in the existing strategy engine. The policy starts without the exact stability or deposit layout and competes against the existing scripted opponent. Use `--duration` for 360–720 seconds, `--layout` for the referee’s resource assignment, and `--known-stability` or `--known-layout` for information supplied before the match. Use the existing root Python environment if your ROBAFIS environment lacks the strategy dependencies. `python trial.py referee` tests a contested deposit, an opponent extraction that moves stability from 71 to 69, observation after the change, and maintenance with explicit resume. The strategy engine covers the broadest rule set. The Webots match above tests those rules against actual simulated movement and cube positions, with coverage limits recorded in the rehearsal table and saved trials.

The independent observer records the cube's departure and final location. At each 32 ms step it approximates the swept envelopes of the deck, wheels, caster, rack, pads and a nearby carried cube using rectangles derived from the Webots geometry. Touching a deposit boundary counts. Numerical margins are model estimates at that sampling interval. The observer, referee data and scoring are outside the robot's navigation inputs. **verification/trials.json** contains the outcomes, parameters and event traces. The `navigation_upgrade` entry records the latest Webots campaign, the Start → Reset → Start session through the live Governor, and the measured turn and axle errors. The previous trial records remain under `runs`.

## Arena and sensing calibration

The arena origin is its centre. +x points to the right on the north-up print and +y points into the north colony. The south placement rotates the colony-relative frame by 180°. Robot forward is local +x and its right-hand rack extends along local −y. The printed field is 1.30 × 1.10 m with a 10 mm black outline. The colony boundary stripe centres are at y = ±0.20 m. The three 0.20 m-square deposits have centres at x = −0.35, 0 and +0.35 m with y = 0. On the north side, the 0.15 m-square stations lie at y = +0.375 m. From west to east they are Recycling, Industry, Farm, Habitat and Observation, at x = −0.45, −0.225, 0, +0.225 and +0.45 m.

From the repeatable start, navigation integrates wheel travel and a stationary-bias-corrected gyro. North-up heading is 0° along +x, positive counterclockwise. The mission computes in its colony-relative frame. The Governor rotates south-side estimates, headings and station graphics back into the north-up field frame. The frame origin is the drive axle midpoint on the vehicle. The simulated line camera is 150 mm forward, the right sonar is 50 mm forward and 74 mm right, and the retracted gripper sensing point is 106 mm forward and approximately 114 mm right.

The stripe corrects lateral position once the line sensor has a stable reading. The line sensor crosses the stripe during approach. During tracking it sees a roughly 47 mm-wide strip of floor under its nose. That view stays on the stripe, roughly 100 mm from the nearest resource outlines and 100 mm from the nearest construction outlines. In the recorded run the line sensor continued to see the same stripe at both scan and carry positions. Along-stripe x comes from the start survey plus dead reckoning. It carries a provisional allowance of ±(8 mm + 2.5% of travelled distance). Near a station boundary the controller leaves the return unassigned and stops the self-test. The fixed D2 prescription and blue reading cannot establish the exact x of a cube placed in that deposit. Restarting from a known placement restores the pose reference.

The official self-test presets the state to Stable. The two `observation-*` trials start with unknown state and change the indicator while the robot is away, after the referee's simulated opponent extraction. The downward sensor should report Alert after visiting the horizontal card. The vertical A6 card tests the current sightline and may leave the state unknown. CDC pp. 6 and 13 give the two different geometries.

The pose-estimator wheel radius is 32 mm, or 201.1 mm nominal travel per revolution. Both signed encoder angles increase in forward travel. The simulated geometric track is 154 mm. The effective track for encoder-based pivot comparison is 170 mm, derived from the measured wheel/gyro ratio in the physics model. It accounts for model tyre and caster scrub. Opposed wheel commands slow near the target. Completion requires ≤0.86° gyro angle error and 120 ms with yaw rate ≤0.035 rad/s. A gyro/encoder disagreement over 6° stops the run. Webots physics steps every 16 ms and the endpoint sends a sample every 32 ms. A sensor timestamp gap over 200 ms during a mission or a link timeout stops motion. Three accelerometer axes are logged for bumps or stability review.

Station and deposit identities come from the field map. D1 is west, D2 is centre and D3 is east in the north-up display. A sonar return establishes a candidate object's estimated centre and apparent width. The beam footprint makes this wider than a 30 mm cube, and the tested Water returns appear about 79–80 mm wide. The controller checks for a complete return with usable edges, an unambiguous centre in D2 and plausible rack reach. It subtracts the 56 mm sonar-to-gripper forward offset to align the stop. The gripper RGB reading is taken after the rack reaches its target, roughly 9 mm above the top of an ideal cube in the Webots model. The stripe and lateral range estimates guard extension against the 95 mm hard stroke. The tyres remain within 32 mm of the axle in the forward direction. The rack slides sideways on a guide 106 mm forward of that axle, with approximately 40 mm modeled forward clearance to the tyres after allowing for the open jaws. The independent observer checks the swept body, wheels, caster, jaws and carried cube against the field and deposit boundaries. An obstacle-like wide profile, uncertain or wrong colour, missing edges, out-of-reach alignment, lost line or inconsistent turn prompts a stop.

The official self-test prescribes Water at D2 and Habitat as the destination. For standard matches the mapped recipes are Habitat (Water + Materials), Farm (2 Water), Industry (2 Materials + Energy), and Recycling (Water + Materials + Energy). Colour intent follows the rule categories blue Water, red Materials and yellow Energy. The official self-test requires Water. The single-delivery Industry trial uses Water to exercise geometry. In the standard 3D match the strategy routes all three colours using the shared recipe table. Recipe-by-recipe construction and long-match repeatability remain acceptance tests.

| Parameter | Provenance and current model |
| --- | --- |
| Drive motor and wheel | Makeblock 185 rpm label at 9 V. 32 mm wheel radius is the current model. A direct drive gives 0.62 m/s at the listed motor speed by calculation. The packet cap is 3 rad/s or 0.096 m/s. |
| Collector | Makeblock 86 rpm label. A nominal 10 mm pinion pitch radius gives a calculated 90 mm/s for direct drive. Webots commands up to 65 mm/s. The rack stroke starts at 82 mm and has small stripe-based correction within the simulated travel. |
| Jaws | Provisional Webots values of 2 rad/s nominal, 3 rad/s cap, 0.07 N·m motor torque and 1.8 pad-wood friction. |
| Chassis and sensors | Two drive wheels, caster, rear MegaPi, right-side sonar and colour sensor above the jaws are based on the photos, existing model and Task 73 layout. Mount positions, centre of mass, supported wheel spacing, grip, slip and sensor noise still need measurement. Simulated line reflectance and colour use cameras as sensor proxies. |
| Repeatable bench calibration | Use the sequence below to replace the model parameters with measured values. |

### Physical calibration sequence

1. Mark a reference on each wheel. Drive straight at low speed over several revolutions and measure loaded travel per revolution on each side. Check both encoder signs and the conversion from ticks to radians.
2. On an open floor, command a slow quarter-turn and half-turn in both directions. Measure the angle externally from two floor references. Compute effective track as `(right travel − left travel) / measured angle in radians`. Record repeatability and tyre slip, with and without a carried cube.
3. Keep the robot stationary on level ground and record gyro Z offset and variation. Compare gyro-integrated angle and encoder angle on the above turns. Log the three accelerometer axes for the stationary baseline and through each stop and turn.
4. Sweep the installed line sensor laterally across grey, black and white at its final mount height. Record the raw channels, transitions and useful alignment tolerance. Follow a marked test distance alongside the stripe and compare estimated x with the ruler.
5. Measure the sonar and gripper locations from the axle. Scan a known cube at several ranges and speeds, logging the encoder position at each edge, then compare estimated centre and width to a ruler. Repeat with an empty area and a wider obstacle.
6. Measure rack and jaw home, useful endpoints, battery-dependent movement and loaded slip. Check lateral reach with the tyres on the stripe. Record gripper RGB on known blue, red and yellow cubes, grey paper and white paper at the true pickup height and under venue lighting. Take readings again after retraction and release to check what the sensor can actually confirm.

An envelope-only axle comparison used the current deck, wheels, caster and stowed gripper bounds. Moving the model axle 67.5 mm toward the deck centre reduces the maximum modeled pivot radius from 212 mm to 173 mm. The lower edge during the selected half-turn at stripe y = 200 mm remains about 46 mm from centre, so moving the axle alone leaves the reach into the resource side. It also shifts the gripper's longitudinal axle offset from 106 mm to 38.5 mm. These are calculated model dimensions. Before altering hardware, check tyre and rack clearance in CAD, fully loaded grip and stability, the measured line sensor position relative to the new axle, and the actual swept envelope.

## Rule-to-test checklist

| Official rule | Evidence |
| --- | --- |
| CDC pp. 4–7 and 14. Scale, zones, match setup and start inside own colony. | Field-derived arena, four start placements, hidden initial information in seeded headless matches. |
| CDC pp. 9–14. Collection validation, four recipes, resource consumption, repeated builds, stability and respawn, and final prosperity. | Existing strategy rule and simulator regressions, complete seeded match event traces. |
| CDC pp. 13–15. Indicator and autonomy. | Indicator geometry trials, delayed robot observation of an opponent-triggered change, and separate referee state. |
| CDC pp. 15–18. Boundary, occupancy, twenty-second limit, opponent colony, collision, stop and restart. | Webots footprint and stop trials, simulated sonar obstacle at an occupied deposit, and strategy engine tests for contention, contact and restart. |
| CDC pp. 16–17. Water to Habitat and completion within two minutes. | Independent Webots cube position, departure from the centre deposit, timing and completion notification. |
| Regulations pp. 11–12, Art. 9.6. Bonuses, deductions and final score. | Seeded match score breakdown and existing strategy regressions. |

The official sources are in **../../Documentation/02_Project_Reference/Official_Documents**. The 18 November organizer clarification in the meeting minutes allows mechanical substitutions while retaining the specified reference electronics and actuators. The competition status of a separate automatic offboard controller remains to be confirmed against the Governor restrictions in CDC pp. 14–16.

## Run the Webots prototype

1. Open **Open Governor.command** from Finder.
2. Open **worlds/colonyafis.wbt** in Webots. Press **Play** in real time.
3. Wait for **Idle** in the Governor and press **Start**. The sequence scans, picks up the cube, retracts, then turns and holds. The Governor shows the latest range, rack position, travel and turn.
4. To interrupt the engineering sequence, press **Emergency stop**. **Stopped** confirms the simulated endpoint applied its stop behavior. To run again in engineering mode, click **Reset simulation** while Webots is playing. Press **Play** if Webots returns paused, then **Start** when the Governor shows **Idle**. You can also use **File → Reload World** in Webots. Practise explicit Resume using the supervised trial cases above.
5. Leave Webots stepping while inspecting telemetry in the Governor. Pausing Webots during a run also interrupts the sensor stream, which can trigger the link timeout.

For Webots tests, save **colony/navigation.py** in VS Code, use **Reset simulation**, then click **Start** once Idle. Press **Play** first if the simulation is paused. Start reads the saved navigation file for the next run. Keep the Governor window open. Relaunch the Governor after changes to the HMI, host, or packet code, or when testing Python edits on the physical serial connection. Use `python governor.py --record path/to/new-file.jsonl` to capture sensor packets and replies.

Set `SPEED_MULTIPLIER` near the top of **colony/navigation.py** to scale forward driving, reversing, turning, rack travel, and jaw opening and closing. Use `1.0` for the baseline or `1.25` for 25% faster motor commands where the limits allow it. Both wheels scale equally when the command reaches the 3 rad/s limit. The rack tops out at 0.065 m/s and the jaws at 3 rad/s. The pause to close the jaws scales with actual jaw speed. The sensor settling time stays fixed.

## Connect the physical robot

The serial option needs pySerial, a paired module that exposes a serial port on macOS, and MegaPi firmware that implements the contract below. The actual Bluetooth module, firmware, baud rate and hardware mappings remain to be verified. If the module uses Bluetooth Low Energy characteristics, add a BLE transport for the same packets after confirming the module and its service. The current serial option expects a serial byte stream. The local 20 November team update assigns robot-side supervision firmware and emergency-stop behavior to Zeyad and the Governor to Tony. No deployed MegaPi firmware or agreed wire packet was found in the project files. The proposed telemetry, jaw and rack feedback, real line-sensor interpretation and Bluetooth profile need bench verification. The CDC limits Governor commands during execution to start and emergency stop. Its system interface also provides a resume order following an emergency stop. The engineering profile exercises laptop-driven motion. The supervised profile exercises the proposed robot-autonomous split. Competition use of laptop-driven actuator control is unconfirmed.

```bash
python -m pip install pyserial
python governor.py --serial <robot-serial-device> --baud <firmware-baud>
```

The current navigation uses a configurable wheel radius (32 mm matches the current Webots geometry), signed wheel angles in the forward direction, an 82 mm simulated rack stroke, and a continuous simulated line offset. Before enabling the physical drive, measure the wheel radius and rack travel, determine how real rack and jaw commands are implemented, and map the actual line sensor readings. For a two-channel sensor, characterize the discrete outputs and tune the steering against those readings.

## Packet contract

Each message is one UTF-8 JSON object followed by a newline and limited to 2,048 bytes including the newline. The robot sends one sample with a strictly increasing sequence number and sensor timestamp, then awaits the matching response. Start the sequence anew when reconnecting. Test the sample rate against the Bluetooth link and the selected baud rate.

| Direction | Fields |
| --- | --- |
| Robot to Mac | `v=1`, `kind="telemetry"`, integer `seq`, `state` (`idle`, `running`, `stopped`, or `fault`), and `sample` |
| Sensor sample | `time_s`, `wheel_rad` (left then right), `rack_m`, `sonar_m`, `line_offset_m` (positive left, null if lost), `rgb` (0–255), `gyro_rad_s` and `accel_m_s2` (three axes each, yaw rate on Z). Optional Webots diagnostics are `line_dark_fraction` (0–1), `jaw_measured_rad` (left then right), and `rack_stowed` (boolean) |
| Mac to robot | `v=1`, `kind="command"`, matching `seq`, and `action` (`idle`, `drive`, or `stop`). `drive` includes `wheel_rad_s` (left then right), `rack_m`, and the symmetric `jaw_rad` target. Optional `rack_speed_m_s` and `jaw_speed_rad_s` specify actuator speeds. Webots applies them directly. MegaPi firmware must implement and independently limit those fields for physical speed control. Extra navigation fields are optional diagnostics. |

The robot starts with drive disabled. It checks the reply version, sequence and setpoints before applying each drive command. A stop request or invalid, missed or late reply during motion must stop movement locally and latch the stop. Report the applied stop in the next telemetry packet. The Webots endpoint allows 250 ms for a reply and stays stopped on reconnect. Hardware stop behavior and timing require a bench check with the actual motors and firmware.

In supervised mode the Governor replies with the matching sequence and endpoint boot identity and one of `idle`, `start`, `stop`, or `resume`. The next sample acknowledges the action with sequence, resulting endpoint state and robot clock time. It also reports the implementation revision, recovery convention, stop reason, reason Resume is blocked, and mission status. The endpoint requires about 160 ms of steady wheel, rack, jaw and gyro samples before reporting stationary evidence. The endpoint uses full precision internally and rounds diagnostic telemetry to stay within the 2,048-byte limit. The link rehearsal uses 115200 for the local pseudo-terminal. Enter the agreed physical baud rate for the real radio. The serial path retries after read/open failure. Pairing and the device path must already be correct for the adapter to reconnect.

Recorded JSONL frames retain endpoint sample time and add Mac monotonic timestamps immediately after full-frame receipt and after the write returns. The difference within a frame is Mac response processing and send time. End-to-end one-way Bluetooth latency needs synchronized measurement or an external observation. Compare a stop request, the endpoint's acknowledged state and the time actual motion ends as separate observations.
