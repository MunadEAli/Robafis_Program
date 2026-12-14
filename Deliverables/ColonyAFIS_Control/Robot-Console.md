# ColonyAFIS robot console

Open **ColonyAFIS.app** in this folder. It starts in Simulation with no USB connection. Keep the app beside the console folder. The existing ROBAFIS environment and Webots R2025b are required.

## Try a line test

1. In **Line following**, choose **Simulation**, **USB** or **Bluetooth**. Set **Seconds per leg** from 0.5 to 20 in steps of 0.1. The requested value stays visible across modes.
2. In simulation, choose steering and playback, then **Run simulation**. Webots models a single leg. It uses saved model settings including simulated faults. Only physical runs support the turn. The three modes share the sensor display, steering plot and stop control.
3. For the original 700 ms USB comparison use **Other tests → Line comparison**. That dedicated short test retains the comparison firmware settings.
4. In **Run history**, filter by experiment and choose **Review**. Drag the slider through saved samples. **Compare latest** pairs available simulation and physical results. Check that the durations, starting conditions and control modes agree. **Use settings** loads a console simulation for another trial without starting it.

## Change a test

**Modules** lets you reduce or disable either simulated wheel, swap the line eyes or hold them on white or black. For pickup and delivery, try a missing or frozen gyro, no sonar echo, an invalid colour reading, a stalled rack or jaws that fail to close. Each card shows where that setting applies. **Restore normal module states** clears all simulated faults.

**Parameters** controls motor response, power, timing and line sensing. Direct PWM appears on the bench when you choose that test. Changes apply to the next relevant simulation. **Save defaults** remembers them, including faults. **Last saved** undoes unsaved edits. **Project values** loads the original model. Manual controls, Governor and offline verification keep their own settings.

A dash means no sample. The 4B jaw state is an estimate based on timing. Some existing experiments have summaries only. **File** reveals the source. Session requests, logs, local simulation defaults and calibration backups are under reports/console. Comparison runs use the existing project log folders.

## USB and Bluetooth line tests

Select a link under **Line following**. Close other serial and Bluetooth clients before choosing **Connect**. USB expects one serial device and may restart the MegaPi. Bluetooth looks for Makeblock_LE703E97931507. Allow macOS Bluetooth access if prompted. Connection reads the build and drive settings. No motor command is sent on connection. Disconnect before switching modes.

Enter seconds, then **Apply**. The app displays the confirmed board duration. If the board already has that time, you can review directly. With older firmware the app selects the shortest preset covering the request. For intermediate times the Mac sends Stop at the requested time from command dispatch. This is approximate. A lost connection can leave the robot moving until the displayed board timeout. Allow space for that whole duration or use updated hw_robot for onboard timing. The 700 ms comparison is independent.

- Use **Read eyes** to check left black and right white on the stripe. **Read gyro** streams heading. Each button also pauses its stream.
- **Calibrate gyro** needs two seconds of stillness. Calibrate after each reconnect to unlock the turn. Earlier firmware can report bias without using it for steering. Look for “yaw damping” in the run log on updated smooth steering firmware.
- The steering button cycles Smooth, Medium and Strong. Check the reported preset before reviewing motion.
- **Review physical run** opens a separate confirmation with Cancel as the default. Start with a clear path, verified wiring, stowed rack and left eye on black. **Stop** or Esc sends a stop request. Keep the motor switch within reach. If the link drops or the robot fails to stop, cut motor power immediately.
- The turn option requires the firmware to advertise uppercase G. The timed run must end while tracking. The robot attempts a half-turn, checks the stripe and stops. Choose **Turn 180° and stop on stripe** to finish there. **Turn 180° and follow back** authorizes two timed legs in one confirmation. The Mac sends a single return command only after a normal timed finish, a measured turn of 165–195° and confirmation of the left eye over black. Missing confirmation, an interrupted link or a stop cancels the return. The second leg runs for the same selected duration. This does not guarantee an exact return position.
- During calibrated Smooth runs, the console requests a stop if both eyes stay white on the near side for at least 400 ms and the reported heading changes by 20° or more. This depends on live telemetry. The firmware retains its independent timeout.
- Open the session folder from **Session log** for BLE and USB logs. These are raw command and telemetry files, separate from Webots comparisons. The steering graph shows the right minus left wheel requests. Heading comes from the gyro.

## Other USB tests

Review the test checklist and commissioning guide first. Selecting **USB** under **Other tests** changes the controls without opening a port. Simulated faults and tuning do not transfer. The dedicated USB comparison tests keep the 700 ms limit and request 140. Use the correct firmware and close other serial monitors before a USB session.

**Review USB session** asks for USB before connecting. Motion requires a separate operator confirmation. **Stop** requests interruption. Keep the physical motor switch accessible and cut motor power if the robot fails to stop. A software status alone cannot confirm standstill.

**Read sensors** uses the disarmed delivery firmware. **Check line eyes** uses the drive firmware. Physical **Parameters** edits the delivery profile. Enter measured values only. Review the changes and type SAVE to store them with a backup. Incomplete calibration keeps delivery locked. Verify wiring against the actual robot before commissioning.

Stationary physical pickup remains in the hw_team console. Firmware changes remain in the original launcher. For its numbered menu, run `./Open\ Robot\ Comparison.command --terminal` from this folder. No firmware is installed by the GUI.
