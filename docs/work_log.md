# Work log

What we changed, what we tried, and what came out of it. Newest day first.

**How to use it**
- Add an entry whenever something is tried on the robot, including things that did not work.
- For each attempt: what we tried, the result (numbers and log name), the decision, and what is next.
- Status: **works** / **partly** / **not working** / **removed** / **not tested**.
- Raw monitor logs (`logs/`) are not in git. Copy the useful numbers to `tests/results/`.
- Code that was removed but may come back is kept as a patch in `docs/experiments/`.

## Current state (17 Dec 2026)

| Part of the auto-test | Status | Note |
| --- | --- | --- |
| Start move: drive to the line and join it | works | key `D`: 8 out of 8 joined, no longer turns too far. Backing up after it: 4 runs, too little and jerky, changed, not tested again. Key `T` (turn on the spot): 2 out of 2. Start position is provisional |
| Line following | works | |
| Find the cube (ultrasonic) | partly | straight and tilted cubes at 10-20 cm are found; closer than ~9 cm, or turned near 45 deg, often no echo. Cause for the close ones not known |
| Pick: side search with the colour sensor, then grip | works | 17 Dec, last version: fast and accurate enough (AlHaitham), no logs kept. Reach: cubes up to ~15 cm from the ultrasonic. The jaws have no sensor: "picked" does not prove there is a cube |
| 180-degree turn (`G`) | works | right: 4 out of 4 on the stripe, 2.0 s. Since 17 Dec it no longer steps back when it rolled past the stripe: line following steers back |
| Place in Habitat | works | 750 pulses. Since 17 Dec the jaws open while the arm comes in, and close after 3 cm |
| Full sequence (START on the HMI page, or key `A`) | works | 17 Dec: 21.3-34.3 s for the complete runs in the logs; several of those had cubes out of reach |
| HMI over Bluetooth (`tools/hmi/index.html`) | works | every run of 17 Dec was started from it. STOP confirmed in 33-64 ms |
| Boundary stop, deposit timer | not written | |

## Decisions and measurements

| Date | What | Value | Status |
| --- | --- | --- | --- |
| 15 Dec | Auto-test start position | x = 31.25 cm, facing the line, ~15.5 cm from the line sensors to it (the plan said 47.5) | provisional: we are free to choose |
| 15 Dec | Objects on the mat in the auto-test | only the blue cube | confirmed |
| 14 Dec | Arm OUT limit, longer rack | 1300 pulses, some travel left beyond (old rack: 840) | confirmed |
| 16 Dec | Colour sensor ahead of the jaws' middle, along the arm | ~3.5 cm (5.4 was calculated before) | seen on the robot (AlHaitham) |
| 17 Dec | Arm, pulses per cm | 95 (10.7-11 cm = 1034 pulses out, 1017 in) | measured (AlHaitham) |
| 17 Dec | Arm in: colour sensor / ultrasonic stick out | ~8 cm / ~2 cm | measured (AlHaitham) |
| 17 Dec | Open jaws | ~6.5 cm apart; colour sensor ~1.5 cm ahead of their tips | measured (AlHaitham) |
| 16 Dec | Jaws' travel, open to closed | 2.0 s, ~74 % of the old 2.7 s | 70-75 % seen on the robot (AlHaitham) |
| 16 Dec | Retracted arm | 3.4 cm farther into the robot, same rack | measured (AlHaitham) |
| 16 Dec | Arm distance for the Habitat drop | 750 pulses (936 was calculated: too far) | set by AlHaitham, to be checked |
| 15 Dec | Arm distance for the Habitat drop, before the 16 Dec change | 746 pulses | replaced |
| 15 Dec | Wheel travel | 0.05504 cm per pulse (143.0 cm = 2598 pulses) | measured |
| 15 Dec | Middle of the jaws | 8-8.5 cm ahead of the wheel axle (towards the ball) | measured |
| 15 Dec | Ball | 11.5-12 cm ahead of the axle | measured |
| 15 Dec | Front-most point of the robot | ~19 cm ahead of the axle | measured |
| 15 Dec | Rear-most point (batteries) | ~8 cm behind the axle | measured |
| 15 Dec | Width, outer edge of wheel to wheel | 14 cm | measured |
| 15 Dec | Retracted gripper | sticks out ~10 cm beyond the left wheel | before the 16 Dec change, measure again |
| 15 Dec | What counts as inside the colony | the points touching the ground: both wheels and the ball | confirmed (AlHaitham) |

`include/robot_design.h` still has the design values (arm at 0 cm, front at 9 cm from the axle), so the
turning-radius check does not describe the real robot. Only the ground contacts count for the rules: the
ball turns at ~12 cm from the axle's middle, within the 12.5 cm limit. The overhang (front ~19 cm, gripper
~10 cm on the left) can still touch cubes or the other robot.

## 17 December 2026

### Wobbling after the 180-deg turn: no turning back on the spot - not tested on the robot
- **Seen (AlHaitham):** after the turn the robot tries to correct its orientation several times.
- **Why:** the wheels are cut when the left eye sees the stripe, then the robot rolls on 3-4 deg, often off the 1 cm stripe. It then turned
  back, rolled past the other way too, and turned again, at most twice (log 261215-174455: 176.3 -> 180.1 -> 174.5 -> 179.3 deg,
  ~0.9 s). In the logs of 15 Dec, 3 of 9 turns did not stop on the stripe.
- **Changed:** rolled past = done. Line following starts at once, knows on which side the line is, and steers back while driving.
- **PC test:** 250 simulated turns, left and right, 200 of them rolled past: the line was never lost.

### Cubes at any angle: sideways search with the colour sensor - works, the standard pick
- **Needed (AlHaitham):** the auto-test works with a straight cube. In a match nobody chooses how the cube lies.
- **Measured (AlHaitham):** open jaws ~6.5 cm apart. Colour sensor ~1.5 cm ahead of the jaw tips, looking down; it sees a cube a bit before
  it is above it, also a bit to the left or right.
- **Seen (AlHaitham):** cube at a + angle: the gripper stops ahead of it, at a - angle behind it. As theory says.
- **What the jaws forgive:** (6.5 - 3) / 2 = 1.75 cm for a straight cube, less for a tilted one: only about 5-7 deg of tilt.
- **Programmed, not tested on the robot** (then with a switch; `src/core/side_search.h`;
  AlHaitham's order of moves): after the ultrasonic, drive 9 cm past the place it gave while the jaws open and the arm goes out, jaw tips 2 cm
  short of the distance heard. Measure the background. Back slowly (~7 cm/s): the strength of the cube's colour rises, peaks, falls; at half
  the peak, stop. Jaws level with the middle of the strong readings, then straight out to the cube and grip. No colour: as before.
- **How far out to grip:** the cube's middle is (distance heard + 1.5 cm) from the place heard; off = how far along the line it was found:

$$
y = \sqrt{(d + 1.5)^2 - \text{off}^2}
$$

  The jaws' middle stops 1.7 cm before that: set so that a straight cube is gripped at the same arm position as in the complete run of 17 Dec
  (heard at 10.4 cm, colour first seen at 361 pulses, jaws closed at 727).
- **Measured (AlHaitham), arm in:** colour sensor ~8 cm out, ultrasonic ~2 cm out. **Arm: 10.7-11 cm = 1034 pulses out, 1017 in: ~95 pulses per cm**
  (56 was a guess). Checked on the 7 picks of 15 Dec: the first sight was within 2 cm of where this scale puts the cube's face.
- **So the "6.5 cm" after the first sight was really 3.8 cm,** which fits the sensor being ~3.5 cm ahead of the jaws. Same pulses, true cm now.
- **Reach:** 1300 pulses put the jaws' middle ~16 cm from the ultrasonic's front. A straight cube whose near face is farther than ~15 cm is
  out of good reach (since the arm was moved 3.4 cm into the robot). The deposit goes on to ~20 cm.
- **Risk:** at 2 cm the jaw tips can touch the corner of a cube tilted by 30 deg (~0.4 cm).
- **PC test:** cubes up to 6.8 cm to either side, middle found within 1 cm.
- **First runs, 17 Dec (`tests/results/2026-12-17_hmi_side_search_134119.csv`):** search off: complete, 28.7 s (so the new pulses per cm and the turn without stepping
  back did no harm). Search on: 2 of 2 failed. Cube heard at 10.4 and 9.9 cm, the robot stopped, then drove on at once without picking.
- **Why:** the messages printed at a cube stop block the program for ~65 ms. The search gave up when the gyro was older than 60 ms, so it stopped at its
  first step, and the auto-test took that for "no cube in the jaws" and searched on.
- **Fixed, not tested on the robot:** the search waits up to 400 ms for the gyro. If it is ever cut short, the auto-test stops and says so.
- **Second runs, 17 Dec (`tests/results/2026-12-17_hmi_side_search_134958.csv`):** 2 of 2 failed, cube heard at 10.7 and 11.4 cm. The robot drove ahead, put the arm out, came
  back, and stopped when the colour had peaked: "the arm is not back in", ~4.3 s after the cube stop. (One more run found no cube: 3 echoes in 67 readings.)
- **Why (from the code):** the search ended inside the colour reading, at another place in the loop than where the program waits for its end. So the
  result was never used: no line-up, no grip. The PC tests only checked the search by itself.
- **Fixed, not tested on the robot:** a colour reading only notes that the cube has passed; the search ends in its own update, where the line-up and the
  grip follow. The PC test now checks this.
- **Third runs, 17 Dec (`tests/results/2026-12-17_hmi_side_search_140132.csv`), that fix works:** 7 runs with the search on, 3 found the cube by ultrasonic, 4 heard nothing
  (0 echoes in 67-68 readings). How each cube lay was not written down.

| Heard at | Result | Cube's middle, from the place heard | Peak, after the start of the way back |
| --- | --- | --- | --- |
| 10.6 cm | complete, 28.1 s, jaws closed at 723 pulses | 2.6 cm ahead | ~7 cm |
| 12.6 cm | complete, 30.1 s, jaws closed at 816 pulses | 5.9 cm behind (~25 deg) | ~15 cm |
| 15.1 cm | ran to the end, but no colour seen in the search or the pick: probably nothing in the jaws | - | - |
| 10.7 and 11.4 cm (second runs) | stopped at the peak | ~0 | ~9-10 cm |

- **How the peak was estimated:** the robot did not report it. The size of the offset comes from the arm position at the grip, the side and the last row
  from the time each run took (arm ~205 pulses/s, robot ~7 cm/s). So +- 1.5 cm for the last column.
- **Seen (AlHaitham):** the arm sometimes pushed the cube along on the way back; the robot sometimes drove too far past the cube.
- **Why it pushed:** a corner of a cube tilted by 30 deg is 2.2-2.5 cm nearer than the distance heard, and the jaw tips were only 2 cm short. The open jaws
  reach 3.25 cm to each side, so a tip got to the corner before the colour sensor was over the cube.
- **Changed, not tested on the robot:**
  - First look with the tips 3.5 cm short. From there the sensor should see only tilted cubes (from ~20 deg).
  - Nothing seen = nearly straight: arm 1.5 cm farther out, second look going forward. Costs ~3 s.
  - Far end 7.1 cm past the place heard for a cube at 10.6 cm, 7.9 at 12.6, at most 8 (it was 9), the last 3 cm slowly.
  - The page shows where the cube was and how far the peak came after the start of the look. The earlier message never arrived (too long?).
- **Limit:** a cube tilted more than ~25 deg that lies ahead can be under the sensor already when the background is measured, and be missed.
- **Fourth runs, 17 Dec (`tests/results/2026-12-17_hmi_side_search_141907.csv`), search on:** 11 runs, 7 heard the cube and all 7 ran to the end (28.9-34.3 s); 4 stopped with
  "no cube". The angles, and whether each grip held, were not written down.

| Heard at | Cube's middle, from the place heard | Peak after the start of the look | Jaws closed at |
| --- | --- | --- | --- |
| 10.5 cm | 1.7 cm behind | 8.7 cm | 727 |
| 12.9 cm | 1.2 cm behind | 9.4 cm | 963 |
| 19.1 cm | 3.8 cm behind | 11.9 cm | 1281 (OUT limit) |
| 14.9 cm | 6.6 cm ahead | 1.4 cm | 1021 |
| 19.3 cm | 6.0 cm ahead, seen as yellow | 2.1 cm | 1282 (OUT limit) |
| 20.2 cm | 5.9 cm behind | 14.0 cm | 1281 (OUT limit) |
| 12.8 cm | 1.2 cm behind | 9.3 cm | 951 |

- **The yellow one:** the cube was already partly under the sensor when the background was measured at the far end, so the background was wrong (likely).
- **Close cubes ignored (AlHaitham):** the last three "no cube" runs had 0, 1 and 2 echoes in 67-68 readings, the one before 3. The ultrasonic hardly heard
  them, so this is not a limit in the program (it accepts 3 cm and more, and needs 3 echoes that agree). In all logs a cube nearer than 9 cm was
  recognised only twice (7.1 and 8.2 cm); wide, flat things at 6-7 cm are heard well. Cause not known: tilt, or the cube below the narrow beam up close.
- **Asked by AlHaitham, changed, not tested on the robot:**
  - Drive past the place heard: 2 cm for a cube at 3 cm, 6 cm at 23 cm (the deposit's edges from the ultrasonic), in proportion between: 3.5 cm at 10.5.
  - The background is measured while the arm goes out, not at the far end: there the cube can now be under the sensor.
  - If the colour is strongest at the very start, the cube is farther ahead: forward, at most 4 cm more. Only then it goes past the 2-6 cm.
  - Stop at 75 % of the peak, not 50 %. Within 1 cm of the middle the arm goes out right there. In the simulation it stops ~3 cm past the middle, as
    a colour reading is ~0.3 s old, and the jaws forgive 1.75 cm: then it still drives back first (`SIDE_LINEUP_MIN_CM`, 99 = never).
  - Arm at PWM 160 instead of 100 where it goes to a known place, the last 100 pulses at 100.
  - Pick: jaws open while the arm goes out, also without the side search (there it waits 3.5 cm before the cube until they are open).
  - Drop: the jaws open while the arm comes in, and close again after 3 cm.
- **PC test:** middle found within 1.0 cm, for cubes from 6.8 cm behind to 6 cm ahead, heard at 10.5 cm.
- **Fifth runs, 17 Dec (`tests/results/2026-12-17_hmi_side_search_144247.csv`), search on:** 8 runs. AlHaitham: the peak was often badly wrong, also in the last run.

| Heard at | Search | Jaws closed at |
| --- | --- | --- |
| 20.9, 20.7, 19.6 cm | no colour in either look | 1281-1284 (OUT limit), no cube seen |
| 19.0 cm | 3.4 cm ahead, second look | 1281 (OUT limit) |
| 20.6 cm | 6.1 cm behind, first look | 1281 (OUT limit) |
| 13.0 cm | 3.9 cm behind, first look: wrong (AlHaitham) | 933, 21.3 s |
| 2 runs | no cube: 5 and 4 echoes, nearest 20.7 and 21.9 cm | - |

- **Far cubes:** at the OUT limit the jaw tips are ~18 cm from the ultrasonic, the jaws' middle ~16. Out of reach from ~15 cm on. The program still says
  "picked: Unknown", places nothing and ends "Done", so "Done" does not prove a cube was placed. Not changed yet.
- **Wrong peak in the 13.0 cm run:** the log has only the result, not the readings. Likely: the first look was too far from the cube (tips 3.5 cm short) and
  worked on the weak, jumping signal of its edge. Old logs: 400-1200 over a blue cube, 120-200 at the edge.
- **Asked by AlHaitham, changed, not tested on the robot:**
  - The moment the strength no longer rises (flat or falling), the robot is in front of the cube and the arm goes out. Below 250 only a clear fall counts,
    and only readings at least 0.5 cm apart are compared.
  - It stops 1.3-2.8 cm past the middle in the simulation (late readings, rolling on). Over 1 cm, the wheels bring it back while the arm goes out.
  - Falling from the very start: the cube is farther ahead, the robot goes forward with the same rule. Flat at the start: the arm goes out there.
  - First look with the tips 2.5 cm short (3.5 was too far, 2.0 pushed tilted cubes), second look 1.5 cm.
  - The page logs every reading of the search (`EVT,SIDE`).
- **PC test:** middle found within 0.6 cm, also with readings 8 % off.
- **Result, 17 Dec (AlHaitham):** the best strategy so far, fast and accurate enough. No logs were kept of these runs, so there are no numbers.
- **Decision:** it is now the standard pick after every cube stop. The switch (key `S`, `MAN,SIDE`, the button on the page) and the message for every
  colour reading are removed; over USB the `C,` lines still show the readings. Without gyro or colour sensor it lines up where the ultrasonic
  heard the cube, as before. Some calibration may follow.
- **Still open:** cubes farther than ~15 cm are out of the arm's reach, and the robot still ends with "Done"; close cubes and cubes near 45 deg are hardly
  heard by the ultrasonic.

### Can the ultrasonic tell a tilted cube from a straight one? - not in one pass
- **Asked by AlHaitham.** The sensor only gives a distance, so a tilt can only show in how the echoes change while driving past.
- **Old scans (38 with at least 4 echoes, 9-16 Dec):** the distance changes by 0.02 to 0.60 cm per cm driven, so the scans do
  differ. But the tilt was never written down and the readings scatter by ~0.7 cm, so they prove nothing.
- **Expected:** a tilted cube reflects the sound to one side. Fewer echoes, a lopsided profile, and the cube's middle
  seen in the wrong place: about distance x tan(tilt), 2 cm at 10 deg and 12 cm away. That could also explain part of the bad line-ups.
- **Removed from the program on 17 Dec, the question is answered.** Key `Q`, the script and the guide are kept in
  `docs/experiments/2026-12-17_ultrasonic_tilt_test.patch`.
- **Test:** `docs/ultrasonic_tilt_test.md` (in that patch). Key `Q` makes 8 straight passes in front of one cube, `tools/us_tilt_test.py`
  records and compares.
- **Layout (AlHaitham):** nearest point of the cube always 10 cm from the sensor: it turns round a corner of its near face.
  Middle of the straight cube 13.5 cm ahead of the start, passes of 27 cm. The script corrects for the middle moving.
- **First recording, 17 Dec, discarded (AlHaitham):** driving straight without a line, the robot turned by up to 4.5 deg within one
  pass, mostly backwards at auto-test speed, and ~6 deg over 8 passes. Equal wheel speeds do not keep it straight.
- **Changed, works:** the passes are on the line now. Forward: the line following of a real run. Backward: the gyro
  keeps the line's direction, as the line eyes trail behind the wheels in reverse and steering by them would swing more and more.
  The script shows the heading swing, and `u` removes the last reading.
- **Result (`tests/results/2026-12-17_1318_...` = 0 deg, `..._1319_...` = the rest; nearest point at 10 cm, 8 passes per angle):**
  heading within 3.3 deg of the line. Echoes per pass:

  | Tilt | slow (PWM 80) | auto-test speed (PWM 120) |
  | --- | --- | --- |
  | 0, +-5 | 8-10 | 5-7 |
  | +-10 | 6-10 | 4-7 |
  | +-20 | 4-9 | 3-6 |
  | +-30 | 3-7 | 1-5 |
  | 45 | 0-1 | 0-1 |

- **Straight or tilted:** up to 20 deg the numbers overlap with a straight cube. Best single number at auto-test speed: 77 % right for
  20 deg (echo count), 94 % for 30 deg. But fewer echoes also come from a cube farther away, so the count does not prove a tilt.
  The wobble of the distance looked good when slow (88 %), but found only 4 of 8 tilted passes in the earlier, discarded recording.
- **Near 45 deg the cube is invisible:** 2 echoes in 8 passes, at 10 cm, ~19 cm long. Steering and speed do not help.
- **The robot crept ahead between angles (noticed by AlHaitham):** it did not back up as far as it drove out. In the data: the first pass
  of each angle sees the cube 2.0, 0.4, -0.9, -1.4, -3.6, -4.1 cm from where theory says (0, 5, -5, 10, -10, 20 deg, in that order):
  ~1.2 cm per angle. From -20 on it is within 1.4 cm, so the robot was probably put back there. Echo counts do not depend on this.
- **Where the middle is seen:** with the creep taken out, theory fits within ~1 cm from 0 to 30 deg: the robot sees the cube where it stands
  square to the cube's face. With the distance r to the face, the real middle is (r + 1.5) x sin(tilt) away along the line. At r = 12 cm:
  2.3 cm at 10 deg, 4.6 at 20, 6.8 at 30. The side is unknown.
- **So the straight cube's 1.5 cm offset** may also be this creep or the marks: no correction of the sensor position from this data.
- **Decision (proposed):** don't classify tilt. Treat "no colour seen when the arm reaches out" as the sign of a tilted cube, then look to
  both sides. The retry search of 15 Dec stepped only 2.5 cm: too little for 20 deg, and its arm stopped too early.

### Fewer orientation corrections at the pick and the drop - not tested
- **Why (AlHaitham):** they take too much time and spoil more than they fix.
- **Switched off:** the small wheel nudges while the arm goes out, at the pick and at the drop (`cfg::PICK_YAW_HOLD`). They
  fired from 0.8 deg on and moved the robot while the jaws were reaching.
- **Only for big errors now:** the turn after the line-up, from 4 deg on (`cfg::STRAIGHTEN_MIN_DEG`) instead of 1, and it
  stops within 2 deg instead of 1. On 14-16 Dec the robot was 1.4 deg off (median of 31), more than 4 deg once.
- **Time saved:** ~0.5 s per cube (median: turn 0.35 s, position check after it 0.15 s), up to 1.8 s in the worst case.
- **To watch:** whether the arm's push twists the robot now that nothing holds it.

## 16 December 2026

### Jaws offset 8, arm 4.5 cm past the first sight, drop at 936 pulses - partly
- **Result (AlHaitham, on the robot):** slightly better, but the jaws only just gripped the cube: the arm has to go 2 cm
  farther out. The cube was dropped too far out in Habitat.
- **Changed:** 6.5 cm past the first sight instead of 4.5 (364 pulses). Drop at 750 pulses instead of 936.
- **Learned:** the 3.4 cm added to the drop distance after the arm was moved was wrong: the old value fits better.
- **Next:** test both. Offset 8 stays.

### No cube seen by the colour sensor: close before coming in - not tested
- **Asked by AlHaitham.** The open jaws may be round a cube the sensor did not see. Now they close where the arm ends
  (its OUT limit, or where it got stuck), then the arm comes in. Replaces closing them once the arm is in.
- **The robot can't tell whether it holds a cube,** so the auto-test goes on to Habitat, and reports the picked resource as
  unknown. Before, it searched on, but only farther along the line, so it could not find the same cube again.
- **After the first sight the arm goes 4.5 cm farther,** not 3.5 (AlHaitham: it has to advance more).

### The gripper stops before the cube - open
- **Seen by AlHaitham:** with the jaws offset at 6, most of the time the cube is still ahead of the jaws' middle.
- **The offset:** the robot drives to "cube's middle + offset". Jaws short of the cube = offset too small. The measured
  distance is 8; 6 makes the robot stop 2 cm earlier.
- **The driving is not the problem:** in 40 line-ups of 14-15 Dec the robot ended within 0.2 cm of its target (encoders).
  So the target is wrong: the offset, or where the scan puts the cube's middle.
- **Why the scan is fragile:** it measures while the robot zig-zags along the line. The heading changed by 1.4 deg
  (median) around the echoes, more than 3 deg in 6 of 38 scans, and 1 deg moves the beam ~0.35 cm at the cube. With only 3-4 echoes, one lost
  echo at one side shifts the middle by ~0.5 cm.
- **Decided (AlHaitham):** offset back to 8, then test: cube's middle against jaws' middle with a ruler, 3 runs.
- **Rejected:** a second, slow and straight pass over the cube (3-5 s more): too slow. Maybe a quicker variant, after the test.

### Cube seen once, then lost: the arm came back without closing - changed, not tested
- **Result (`tests/results/2026-12-16_hmi_runs_lost_cube.csv`, jaws offset 7):** 5 auto-tests, none complete. 3 found no
  cube (1, 0 and 3 echoes in ~68 readings; the 3 were counted as noise). 2 found it (3 and 4 echoes, 12-13 cm) and failed the pick.
- **What happened in the pick (AlHaitham, watching):** the cube was at the edge of the jaws. The sensor saw it, lost it, the
  arm reached on and came back without closing. Closing would have gripped it. The log has no "resource detected" in both
  runs, which fits: the second look never confirmed a colour.
- **Why:** after a first sight the arm stopped and looked again; no colour meant "a glimpse", so it reached on past the cube.
- **Is a first sight reliable?** In the 21 first sights logged on 11-15 Dec none was false. One was lost on the second look
  and seen again 42 pulses farther: the same case.
- **Changed:** the first sight counts. Lost on the second look: the arm goes the sensor-to-jaws distance from there and closes.
- **Also:** that distance 3.5 cm instead of 5.4. Jaws offset 6 again. Jaws travel 2.0 s instead of 2.7.
- **Second bug, fixed:** after a failed pick the search ended at once ("line following ended before a cube"). Most likely
  the long message printed there: ~70 ms, more than the 60 ms after which the gyro counts as stale. Not printed any more.
- **Open:** the robot can't feel a cube: if the jaws miss, it goes on to Habitat with nothing. The second try only looks
  farther along the line, not at the same cube. The ultrasonic hears very few echoes (5-7 on 15 Dec, now 0-4).

### Empty jaws close after a failed pick - replaced the same day (see above)
- **Asked by AlHaitham.** Before, after a pick without a cube the jaws stayed open and the robot drove on with them in
  the ultrasonic's way, so it could also miss the next cube.
- **Now:** arm in first, then the jaws close (2.7 s), then the robot goes on searching. Not while the arm comes in, so
  they don't catch or push a cube that was missed. A STOP during a pick still leaves the jaws as they are.

### The cube is not found - open
- **Result (`tests/results/2026-12-16_hmi_runs_after_arm_change.csv`, after the arm and sensor change, jaws offset 8):**
  15:16 complete, 34.9 s (cube found 1.2 s after joining the line). 15:17 did not join the line (gave up after 1.2 s).
  15:23:19 stopped by hand, 2.6 s into the search, no cube. 15:23:48 and 15:24:30: no cube up to the end of the line.
- **Cause not known:** there was no USB cable, and the page's log did not say what the ultrasonic heard.
- **To check first:** the jaws. Between the run that worked and the failures they were opened and closed by hand, and the
  robot counted them only 77 % closed. Open jaws get in the ultrasonic's way. But they were at 77 % before the good run too.
- **Not the cause:** jaws offset 8 instead of 6: it is only used after a cube has been found, and by the pick-up area check,
  which it shifts by 2 cm.
- **Thin margin:** on 15 Dec two cubes were found with only 3 echoes, the minimum.
- **Changed:** the page now shows what the ultrasonic sees while the robot stands still, and its log gets every object seen
  and the number of echoes of each run.

### Colour sensor moved 2.4 cm forward, retracted arm 3.4 cm farther in - not tested
- **Hardware (AlHaitham):** the colour sensor is 2.4 cm farther forward along the arm. The arm, fully retracted, is 3.4 cm
  farther into the robot; the rack has the same length. All runs up to now were made before this.
- **Why the old numbers would fail:** the arm would close the jaws 2.4 cm short of the cube, and drop it 3.4 cm short in Habitat.
- **Changed:** after seeing the cube the arm goes 5.4 cm farther instead of 3 (302 pulses instead of 168). Habitat drop 936
  pulses instead of 746. Colour readings count from 116 pulses instead of 60: the sensor starts 1 cm farther in.
- **Jaws to ultrasonic: 8 cm instead of 6 (AlHaitham).** 8 is the real distance and neither part moved; 6 was a
  calibration, used in the auto-tests that worked. To watch: if the line-up now ends ~2 cm too far, go back to 6. The line-up stops 2 cm farther along the line than before. The
  code still takes the jaws 8.25 cm ahead of the axle (measured 15 Dec), so the ultrasonic is now counted 16.25 cm ahead.
- **Later the same day: 7 cm (AlHaitham),** after one complete run at 8. Not tested yet.
- **Not changed:** OUT limit 1300 pulses: the arm has the same travel as before (AlHaitham). The arm therefore reaches 3.4 cm less far than before. The same cube now
  needs 190 pulses more. Of 16 picks on 14-15 Dec, 4 closed the jaws at 1107-1333 pulses: these would now need
  1297-1523, past the pick's stop at 1290. So cubes farther than ~16.5 cm from the ultrasonic are probably out of reach.
- **Weak point:** cm to pulses uses the guessed 56 pulses per cm, and the pick now relies on it for 5.4 cm instead of 3.
- **Next:** measure the arm's pulses per cm with a ruler, then one pick and one drop.

### Commands over Bluetooth with an HMI page - partly
- **Result (`tests/results/2026-12-16_hmi_autotest.csv`, before the arm was changed):** one complete auto-test started from
  the page, 31.2 s. No STOP in that log, so the STOP time is still to be measured.
- **Why:** START, STOP and RESUME must come from the governor's laptop, not from a USB cable.
- **Starting point:** Alfred's console (branch `alfredmrojo/robot-console`). Its Bluetooth part only runs on a Mac and sends
  the single-letter keys. Kept from it: the BLE service and 20-byte writes, the repeated STOP, the session log, the colours.
- **Chosen:** one web page for Edge or Chrome (`tools/hmi/index.html`) that uses the agreed frames (`docs/hmi_protocol.md`),
  because they have a checksum and an answer to every command. The letter keys still work on USB.
- **Firmware (`hw_robot`):** STOP cuts every motor before anything else. START is refused with the reason when something is
  not ready. RESUME brings the arm in (never into its inner end), then the run starts again from the start position.
- **Checked on the PC:** page against a simulated robot: full run, first STOP lost (sent again), link dropped during a run,
  refused START, RESUME.
- **Arm and gripper by hand from the page (AlHaitham):** retract, extend, zero, open, close, plus small pushes, to reset
  the robot after each failure. "Set closed" (key `J`) resets the jaws' count to fully closed. "Retract" stops 30 pulses before zero by the encoder. Not tested on the robot.
- **START is now also refused (page and key `A`) when the jaws are counted less than 1.8 s closed, or still moving.**
- **Next:** press STOP during a run and note the times (target under 0.5 s, rule 3 s).
- **Open:** should the robot stop by itself when the link is lost? Now it goes on (`cfg::HMI_LOST_STOPS = false`).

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
