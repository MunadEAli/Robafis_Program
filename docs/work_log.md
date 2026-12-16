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
| Start move: drive to the line and join it | works | key `D`: 8 out of 8 joined, no longer turns too far. Backing up after it: 4 runs, too little and jerky, changed, not tested again. Key `T` (turn on the spot): 2 out of 2. Start position is provisional |
| Line following | works | |
| Find the cube, line up | works | jaws offset 6 cm, to be confirmed with a ruler |
| Pick | partly | 6 blue cubes picked on 14-15 Dec; 10.9-16.7 s each |
| 180-degree turn (`G`) | partly | right: 4 out of 4 on the stripe, 2.0 s. Left (needed after a pick): not tested again |
| Place in Habitat | works | key `H`, 1 run: 9.2 s + 2.7 s to close the jaws (the closing is not tested) |
| Full sequence (key `A`, USB or Bluetooth) | works | after the detection fix: cube found 4 out of 4, 3 complete (30-32 s), 1 stopped by key |
| HMI START / STOP, boundary stop, deposit timer | not written | |

## Decisions and measurements

| Date | What | Value | Status |
| --- | --- | --- | --- |
| 15 Dec | Auto-test start position | x = 31.25 cm, facing the line, ~15.5 cm from the line sensors to it (the plan said 47.5) | provisional: we are free to choose |
| 15 Dec | Objects on the mat in the auto-test | only the blue cube | confirmed |
| 14 Dec | Arm OUT limit, longer rack | 1300 pulses, some travel left beyond (old rack: 840) | confirmed |
| 15 Dec | Arm distance for the Habitat drop | 746 pulses | measured, not used yet |
| 15 Dec | Wheel travel | 0.05504 cm per pulse (143.0 cm = 2598 pulses) | measured |
| 15 Dec | Middle of the jaws | 8-8.5 cm ahead of the wheel axle (towards the ball) | measured |
| 15 Dec | Ball | 11.5-12 cm ahead of the axle | measured |
| 15 Dec | Front-most point of the robot | ~19 cm ahead of the axle | measured |
| 15 Dec | Rear-most point (batteries) | ~8 cm behind the axle | measured |
| 15 Dec | Width, outer edge of wheel to wheel | 14 cm | measured |
| 15 Dec | Retracted gripper | sticks out ~10 cm beyond the left wheel | measured |
| 15 Dec | What counts as inside the colony | the points touching the ground: both wheels and the ball | confirmed (AlHaitham) |

`include/robot_design.h` still has the design values (arm at 0 cm, front at 9 cm from the axle), so the
turning-radius check does not describe the real robot. Only the ground contacts count for the rules: the
ball turns at ~12 cm from the axle's middle, within the 12.5 cm limit. The overhang (front ~19 cm, gripper
~10 cm on the left) can still touch cubes or the other robot.

## 15 December 2026

### Auto-test: the cube missed in 5 of 9 runs - fixed, works
- **Result after the fix (log 261215-175556, `tests/results/2026-12-15_autotest.csv`):** cube found 4 out of 4; 3 runs
  complete (30.4, 30.6, 31.8 s), 1 stopped by a key after the pick. Two of the four looked only 2.2 cm wide (3 echoes):
  the old rule would have ignored them. No ping was sent while the sensor was still busy.
- No run without any echo this time, so the cause of those two is still not known.
- **Result (log 261215-174455, blue cube, middle pick-up area, 9 runs):** 4 complete (30.1, 31.8, 32.6, 32.9 s), all
  with the left 180-deg turn back on the stripe (4 out of 4). The other 5 never stopped at the cube:
  - 3 runs saw it and **ignored it as noise**: 3-4 good echoes at 12-15 cm, but only 2.5, 3.7 and 4.0 cm wide, and the
    rule was "under 4 cm = stray echo".
  - 2 runs got **no echo at all** along the whole line (0 of ~55 readings). Nothing to decide on: the sensor did not
    hear the cube. Known cause on 9 Dec: a cube turned ~45 deg reflects the sound away. Not confirmed here.
- **Changed:** a short object is a cube when at least 3 echoes agree within 3 cm (the 3 runs above are now a PC test).
  In the auto-test, echoes outside the pick-up areas are ignored anyway. The auto-test follows at PWM 120, not 140: a
  reading every 1.1 cm instead of 1.3.
- **New in the log:** `# ultrasonic: pings, echoes, sent while still busy` after each scan, to tell a sensor that hears
  nothing from one that is pinged too fast.
- **Open:** the runs without any echo. Idea if it is the cube's angle: a second look, turning the robot ~25 deg to each
  side next to the pick-up area.

### The whole auto-test on one key (`A`) - first version
- **Decided (AlHaitham):** start move `T` (turn on the spot), not `D`. `D` stays available as a key.
- **Sequence (`src/core/autotest.h`):** `T` -> follow until a cube -> line up, straighten, pick -> 180 deg to the left
  -> follow back -> stop with the jaws at Habitat's middle (x = 42.5, axle at 50.75) -> place.
- **Position along the line:** counted by the encoders from the start (axle at x = 31.25 after `T`), kept through the
  180-deg turn. A cube near the left edge of the middle pick-up area makes it back up a little to reach Habitat.
- **When something goes wrong:** a "cube" outside the pick-up areas is ignored; a pick without a cube seeks on once;
  a 180-deg turn that misses the stripe searches for it; anything else stops all motors and prints the reason.
- **IMU:** it stopped answering during a pick (log 261215-172828). It is now set up again by itself every 0.25 s with
  its calibration kept. The cable still has to be fixed.
- Tested on the PC only: the order of the steps and the positions. The left 180-deg turn and the new end of `T` have
  not run on the robot either.

### Check of the cm per encoder pulse - the value stands
- **Why:** after the change below, the retreat of `D` still looks shorter than 10 cm (AlHaitham), while the encoders
  count 9.8-10.0 cm in the 4 runs of log 261215-172828.
- **Result (1 run, same log):** `g` along the line, ~99 cm by ruler, 1812 pulses on both wheels = 0.0546 cm per pulse.
  `DRIVE_CM_PER_PULSE` is 0.05504 (143 cm on the morning of 15 Dec): 0.7 % apart, 0.1 cm over 10 cm. Kept.
- The 1812 pulses were read when the stop key came, without the last bit of rolling (key `p` was not pressed).
- **Open:** the retreat itself has not been measured with a ruler; if it is short, the wheels slip in reverse.

### Start move: `D` backed up too little, and jerkily - changed, not tested
- **Seen (AlHaitham):** it turns 90 deg, drives on a bit, backs up only a little, then follows; turbulent.
- **Cause (log 261215-172015, 4 runs of `D`):** the wheels (encoders) backed up 8.3-8.5 cm, not 10: the program stopped
  them 1.9 cm early for rolling on, but the robot stops within ~0.4 cm. Before that it drove 6 cm
  forward (11 in one run) while finishing the turn (`SETTLE`), so the net retreat was only ~2 cm. And it went from
  19 cm/s forward straight to 19 cm/s backward.
- **Changed:** the turn ends on the spot (no driving on); it stands still 0.15 s; then 10 cm back, counted from there,
  speeding up and slowing down gently (PWM 50 -> 90 -> 50). Ultrasonic expected at x = ~47 when following starts.
- **`T`, same log:** 2 out of 2 joined and followed. The axle stopped 11.3-11.4 cm after the line was seen, about 0.8 cm
  short: `JOIN_AXLE_CM` and `JOIN_ROLL_CM` changed to stop at 12.1. Its turn also ends on the spot now.

### Start move: the ultrasonic ended past the middle pick-up area's edge - two ways, first try
- **Seen (AlHaitham):** once on the line, the ultrasonic is already past the near edge (x = 55) of the middle
  pick-up area. The last runs fit: `D` ended 41-42 cm after the start, the ultrasonic at about x = 62.
- **Way 1, key `D`:** same quarter circle, then 10 cm back along the line (heading held), 0.25 s still, then follow.
  Ultrasonic expected at x = 50-53 when following starts, so only 2-5 cm before the edge (`JOIN_BACK_CM`).
- **Way 2, key `T`:** straight on until the axle is on the line (12.8 cm after the sensors see it), 0.25 s still, 90 deg
  right on the spot, then follow. Ultrasonic expected at x = ~48. The ball goes ~2 cm and the front ~9 cm over the
  left pick-up area (x 20-40) before and during the turn: a cube there could be hit.
- **Simulated:** both join and follow the line. Put down 5 deg crooked, `D` ends up to 2.5 cm beside the line after
  backing up and then recovers; `T` stays within ~1 cm.

### Start move: it turned past 90 deg, then came back - fixed, works
- **Result after the fix:** 2 out of 2 runs (log 261215-171028): turn ended at 90.8 and 90.9 deg, left eye on the
  stripe, following started at once without a search.
- **Seen (AlHaitham):** the robot turns a bit farther than 90 deg, then swings back onto the line.
- **Cause (log 261215-165210):** the quarter circle ended at 84-88 deg, with the left eye already on the stripe, but
  still turning at ~87 deg/s. The program then printed the ~500 characters of line-following settings, which blocked it
  50-100 ms with the wheels still turning, and the wheels need ~0.1 s more to slow down. It ended ~12 deg too far,
  lost the stripe, and the search swung back left at PWM 90.
- **Changed:** (1) nothing long is printed at the hand-over. (2) The turn stops early, by turn rate x 0.1 s, then the
  robot goes straight for 0.1-0.6 s until it no longer turns (state `SETTLE`). (3) If the left eye has seen the stripe,
  line following starts at once, without the search.
- **Simulated:** at most ~3 deg past the line, for wheels that react in 0.07-0.13 s. The simulation does not include
  the blocking print, which is why it did not show the problem before.

### Start move onto the line (key `D`) - works
- **Result:** 6 out of 6 runs joined the line and followed it; the line was seen after 15.9-16.8 cm
  (`tests/results/2026-12-15_start_move.csv`, log 261215-165210). It turned too far at the end: see above.
- **Method (AlHaitham):** straight until a line sensor sees the line, then forward and turning right together, so
  that the 90 deg are done when the middle of the axle reaches the line. Then line following takes over.
- **How:** `src/core/line_join.h`. A quarter circle of 12.8 cm radius, steered by the gyro. Black counts only after
  10 cm, because the zones' borders are ~10 cm before the line.
- **Simulated:** joins the line from 13-18 cm away, put down up to 5 deg crooked, with one wheel 8 % off. The ball
  stays out of the pick-up areas.
- The axle ends ~13 cm farther along the line than it started (x = 31.25 -> ~44), the ultrasonic at ~58: a cube
  right at the near edge of the middle pick-up area (55) could be missed.

### Which way to turn 180 deg - decided, left not tested
- **Rule (AlHaitham):** the ball side always swings over the pick-up side. Gripper facing the pick-up areas: LEFT;
  gripper facing our colony: RIGHT. `LINE_TURN_OVER_PICKUP`; `hw_robot` keeps track of the side, key `F` corrects it.
- Left turns ended off the stripe 4 out of 4 times on 14 Dec, so a turn that rolls past the stripe now steps
  slowly back onto it, twice at most. The last degrees are also slower than on 14 Dec (PWM 52, was 70).

### Place the held cube (key `H`) - works
- Arm out to 746 pulses, 0.3 s still, jaws open 1.8 s, arm in (`src/core/place.h`). If the arm gets stuck on the
  way out, it comes back in without letting the cube go.
- **Result:** 1 run, cube released at 747 pulses, 9.2 s (log 261215-164056). It landed 1-2 cm from the zone's edge
  (inside or outside, and which edge: to be confirmed).
- **Added after it, not tested:** the jaws close once the arm is in, because open jaws disturb the ultrasonic.

### 180-degree turn to the RIGHT, with a log of the eyes - works
- **Changed:** `G` turns right instead of left (`LINE_TURN_LEFT = false`), so the front and the gripper
  swing mostly over our own colony, not the deposits. The stripe counts from 150 deg (165 before).
- **New:** `T` lines show the angle and both eyes during the turn and after it stops.
- **Result:** 4 out of 4 valid runs ended on the stripe, at 178-184 deg, in 2.0 s. Two more runs do not count:
  battery off (the turn stopped itself) and USB cable tangled (stopped at 151 deg, stripe missed).
  `tests/results/2026-12-15_turn_right.csv`, log 261215-161817.
- **Seen:** the left eye reaches the stripe at 174-180 deg and the robot rolls on 2-3 deg after the cut. Other black
  lines are crossed up to ~130 deg, so the 150 deg start of the window leaves ~20 deg of margin.
- The 4 runs were consecutive, so the robot also followed the line again after each turn.
- **Decision:** kept. Still to check: turning with a cube in the jaws.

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
