# Work log

What we changed, what we tried, and what came out of it. Newest day first.

**How to use it**
- Add an entry whenever something is tried on the robot, including things that did not work.
- For each attempt: what we tried, the result (numbers and log name), the decision, and what is next.
- Status: **works** / **partly** / **not working** / **removed** / **not tested**.
- Raw monitor logs (`logs/`) are not in git. Copy the useful numbers to `tests/results/`.
- Code that was removed but may come back is kept as a patch in `docs/experiments/`.

## Current state (15 Dec 2026)

| Part of the auto-test | Status | Note |
| --- | --- | --- |
| Start move: drive to the line and join it | not written | start position is provisional |
| Line following | works | |
| Find the cube, line up | works | jaws offset 6 cm, to be confirmed with a ruler |
| Pick | partly | 6 blue cubes picked on 14-15 Dec; 10.9-16.7 s each |
| 180-degree turn (`G`) | partly | turns 176-181 deg, but has never ended with the stripe confirmed |
| Place in Habitat | not written | arm distance measured: 746 pulses |
| Full sequence, HMI START / STOP, boundary stop, deposit timer | not written | |

## Decisions and measurements

| Date | What | Value | Status |
| --- | --- | --- | --- |
| 15 Dec | Auto-test start position | x = 31.25 cm, facing the line, ~15.5 cm from it (the plan said 47.5) | provisional: we are free to choose |
| 15 Dec | Objects on the mat in the auto-test | only the blue cube | confirmed |
| 14 Dec | Arm OUT limit, longer rack | 1300 pulses, some travel left beyond (old rack: 840) | confirmed |
| 15 Dec | Arm distance for the Habitat drop | 746 pulses | measured, not used yet |
| 15 Dec | Wheel travel | 0.05504 cm per pulse (143.0 cm = 2598 pulses) | measured |
| 15 Dec | Wheel axle to jaws | 8-8.5 cm | measured; ahead of or behind the axle still to be confirmed |
| 15 Dec | Wheel axle to ball | 11.5-12 cm | measured |

`include/robot_design.h` still has the design values (arm at 0 cm, front at 9 cm from the axle), so the
turning-radius check does not describe the real robot yet.

## 15 December 2026

Every pick of 14-15 Dec is in `tests/results/2026-12-15_pick_runs.csv`.

### Retry search when no cube colour is seen - removed
- **Tried:** stop the arm a little past the distance the ultrasonic gave; if no colour was seen, pull
  back, move the robot 2.5 cm back and reach again, then 2.5 cm forward and reach again.
- **Result:** used in 3 picks, no cube picked. Two failed after both retries (19.7 s and 18.3 s), one was
  stopped by hand (logs 261215-131531 and 261215-132543).
- **Likely reason:** the last version stopped the arm at 52 pulses per cm + 40. In 3 of the 6 successful
  picks the colour was only seen farther out than that (19.3 cm: 1165, 18.6 cm: 1209, 16.6 cm: 939 pulses).
  Not proven. The retries also bring the pick close to the 20 s deposit limit.
- **Decision:** removed, to come back to later. The arm again reaches out to its limit when it sees nothing.
- **Kept in:** `docs/experiments/2026-12-15_retry_search.patch`
  (`git apply --ignore-whitespace <file>`, on the commit that added this entry).

### Jaws-to-ultrasonic offset: 8, 4, then 6 cm - partly
- **Tried:** `GRIP_BEHIND_US_CM` = 8 (3 picked), 4 (1 picked), 6 (2 picked before the retry search).
- **Result:** too few finished picks at each value to compare; many were stopped by hand.
- **Next:** measure jaws against cube with a ruler after a few line-ups at 6.

### Turn back to the heading at the cube's centre - works
- **Before:** the target was the average wheel-encoder heading over the last 1.5 s.
- **Now:** the heading recorded at the cube's centre, from the IMU when it is available, else the encoders.
  The turn is slower (PWM 62 / 52, before 80 / 70) and ends with a short reverse brake.
- **Why:** with the IMU at PWM 80 / 70 the robot rolled on 2.4-2.7 deg and one turn failed (log 261215-120702).

### Cube centre from a tighter band of readings - not compared
- Only readings within 2 cm of the cube's distance count for its centre (3 cm before), so echoes from its
  edges shift it less. Unit-tested; not measured against the old version on the robot.

### Arm: soft start and twist correction while reaching - not compared
- The arm's power ramps up over 0.2 s. If the robot still twists by 0.8 deg, short wheel pulses turn it back.

### Jaws taken as closed at power-up
- Before: open. They stay closed so they are clear of the ultrasonic, and the pick opens them.

### IMU dropouts - open
- The IMU stopped answering 5 times. A loose connection, to be fixed later (AlHaitham).

### Colour sensor: restart the measurement after each LED switch (14 or 15 Dec)
- Each reading is now fully LEDs-on or fully LEDs-off, never half of each.

## 14 December 2026

### Longer rack
- OUT limit 840, then 1500, then 1300 pulses.

### Start search for the line - works
- Tried sweeps of 15, 35, then 25 deg, with and without a 40 ms stop on the stripe. Kept: 25 deg, no stop.
- It creeps once an eye has seen the stripe and uses the IMU heading to come back to it after an overshoot.

### Smoother following - works
- Smaller corrections (10, then 5 PWM) after 0.7 s of clean following, plus gyro damping.

### 180-degree turn back onto the stripe (key `G`) - partly
- **Result:** 4 turns, measured 179.9, 176.5, 177.8 and 181.2 deg. All ended "stripe not confirmed". In 5 more
  runs it did not turn, because the line following before it had not ended cleanly (logs 261214-122508, -174042).
- **Next:** find out what the eyes see when the robot stops after the turn.
