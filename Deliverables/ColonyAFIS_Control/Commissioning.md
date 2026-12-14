# Drive tests and Water delivery

Open **ColonyAFIS.app** and use the named experiments in **Test bench**. See the [console guide](Robot-Console.md). Number and letter shortcuts below refer to the original menu, available with `./Open\ Robot\ Comparison.command --terminal`. Start with the [five physical tests](Robot-Test-Checklist.md).

| Task | Webots | Real robot |
| --- | --- | --- |
| Straight drive, 0.7 s | 1 | 2 with `hw_robot` |
| Follow the A4 stripe, 0.7 s | 3 | 4 with `hw_robot` |
| D2 Water to Habitat | V | D with `usb_delivery`, after commissioning |
| Compare saved runs | 5 | 5 |

The normal A4 runs use the encoder speed controller at request 140, and line following uses preset 1 with the left eye over black. **B** measures raw PWM drift and **9** summarizes those direct-power trials for calibration. Set the two measured rates in [drive_profile.json](bench_compare/drive_profile.json) to update the virtual motor response and the mission's feed-forward. Preserve the measurement conditions in the profile. The supplied 490 and 420 ticks/s represent the earlier team power test.

Use **7** if either eye is uncertain. Check a white area, a wide black patch and each edge. S1 is the right eye when standing behind the robot and facing the caster. A run uses the 10 mm stripe and the left eye over black. Both motors must stop at the board timer. Use a longer straight stretch only after the short trial passes. The bench console's `g` and `t` can run a longer isolated follow on this sketch. Older firmware must be replaced before using the launcher tests because its short keys have different meanings.

## Wiring and stationary commissioning

The intended 10 December configuration is left wheel slot 1, right slot 2, rack slot 3, DC jaws on 4B, line on RJ25 port 5, sonar on 6, colour on 7, and IMU on 8. Verify the plugs on the assembled robot. Both wheel signs are negative. Positive rack power extends. Negative jaw power closes.

**U** selects a firmware image and asks before writing it. **I** reads the delivery firmware's sensors while disarmed. **J** gives one explicitly confirmed 100 ms jaw jog. A jaw reading is an estimate based on drive time, and there is no jaw encoder. Use the **team commissioning** image for stationary pickup and release. In its serial monitor, establish the rack reference with **9** and the physically open jaw reference with **6**, then use **0** for pickup and **8** to open. **O** is a short opening jog for recovery. After a successful motion, inspect the grip. **A** records a visible held cube and allows a separate drive command.

The inner rack stop can damage the mechanism. Establish the rack reference without driving into that stop. If you cannot establish a safe reference, stop commissioning. When this guide refers to the **safe stow mark** for delivery, use a measured position about 30 encoder ticks outside the team reference at the inner end. Mark both separately. The automated delivery reference is the safe stow mark. Rocking past this mark is limited in software. Measure the outward limit with a margin before the unsupported end. Keep the wheels stationary during pickup checks.

Set [delivery_profile.json](bench_compare/delivery_profile.json) from physical measurements. The launcher reports missing fields before opening USB.

| Measure | Enter in the profile |
| --- | --- |
| Travel for one loaded wheel revolution, tick count, tread-centre spacing | radius, ticks per revolution, track width |
| Gyro Z during a slow left turn | `gyro_z_sign`; the board must return valid gyro measurements while parked |
| Safe rack motion from the stow mark plus repeatable jaw timing at fixed power | `rack_stroke_mm`, `rack_ticks_out` (maximum 800), positive rack polarity, tested PWM caps, `jaw_close_ms`, `jaw_open_ms`. Time the opening from a successful Water grasp. Ali's 2.7 s travel is an upper bound, not a measured setting for this run. |
| Mounted sonar and jaw geometry in the delivery posture | Sonar and stowed jaws' left distances from axle midpoint, sonar X minus jaws X (forward towards caster), reliable echo distance, and the optical-to-jaw reach offset. Check both the D2 approach and Habitat release reach. Ali's roughly 80 mm lengthwise offset and 30 mm optical offset are starting evidence. Confirm signs and distances at the actual robot. |
| Valid empty view and Water at working distance under arena lighting | Use **I** for LED differential RGB/clear and validity. Enter an empty ratio reference and tolerance after confirming Water and incorrect cubes are distinct during stationary handling. Check empty at stow after release, and Water before closing, after retracting and at the release height. |

Set the profile confirmation fields only after these measurements and a successful stationary pickup and release. Use the marked start pose on the north-colony arena corresponding to axle **(143, 440) mm, facing south** in the rehearsal frame. Start with the rack at the safe stow mark, jaws open and empty, and room for the USB tether. Type **RUN** when positioned. The run takes a stationary gyro bias and an empty colour background before enabling motion.

The board stops all outputs after a 250 ms command gap and invalidates the motion reference on stop. Ctrl+C requests stop directly. After a run, record the physical cube's location in Habitat and check that the rack is back at its mark. An empty gripper and an estimated jaw motion do not establish where the cube landed. The Webots referee checks placement independently.

Drive records are under `Codes/Test/logs/comparison`, including incomplete serial attempts. Delivery traces are under `Codes/Test/logs/delivery`. Option **6** retains the original Governor rehearsal. The USB delivery and team HMI are distinct firmware interfaces.

## 12 December commissioning order

**Keep the live calibration flags false until the measurements are complete.** The aligned Webots case needs a working rate gyro and a clear optical path to the held cube. P8 looks vacant. The photo-offset test stops at grip confirmation and its housing can cross two deposits. Use **P** to see it, **S** for stationary pickup, **V** for aligned delivery, **E** for empty and **X** only for a commissioned physical empty test. X stops on an unexpected candidate. A stopped robot may still occupy D2. End the trial and follow the referee’s recovery procedure.

1. With power isolated, measure the optical centre relative to the pad midpoint along the rack and its height above a held cube. Check the blue beam and cable for occlusion. Aim for about 10 mm free optical gap. If the measured outward offset really is 30 mm, move the head back toward the pad centre, then retest empty, Water and wrong colour through the full stroke. Verify P8 hardware, sign and stable bias before autonomous motion.
2. Measure both loaded wheel circumferences, ticks over several turns separately, actual tread-centre track, external tooth counts and loaded voltage. Use optional `left_ticks_per_rev` and `right_ticks_per_rev` for differing counts. Keep the common wheel value as fallback. Only add `wheel_dead_pwm` from measurements. Record travel and lateral drift against floor marks after settling. Capture independent cold and warm runs.
3. Measure usable stroke in mm and ticks from marked stow, loaded timing in both directions, pad opening, release and held-cube slip. Record sonar face X/Y and stowed pad X/Y from the axle. Add `jaw_forward_mm` for pad X. Measure D2 echo range with neighbours present. Compare stowed and extended tail and cable outlines with the actual arena.
4. Weigh the assembled chassis, axle loads, slider and cube. Recheck full turns, drop and departure clearances. Only then add `route_and_retention_verified` as true after confirming the new route and held-cube signal. Never reuse the simulation fixture. Any change in survey or hardware requires renewed checks.

Calibration records should include date, firmware digest, wiring, surface, battery under load, starting pose, trim, commands, actual distances and stop. Preserve raw runs. Use **9** on fresh direct-power runs. Compare old and new profiles on the same held-out runs before adopting them. Updating drive_profile.json also changes physical delivery feed-forward. Recheck the route before enabling it. See [verification](reports/Verification.md).
