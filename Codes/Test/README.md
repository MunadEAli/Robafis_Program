# ColonyAFIS bench tests

Open this folder in VS Code with PlatformIO. The team commissioning sketch is based on Ali's [10 December revision](https://github.com/MunadEAli/Robafis_Program/tree/63172d403bd191723bd646257614ab27eba98c54), with local motion interlocks and pickup fault handling. Each environment builds one sketch.

| What to test | PlatformIO environment | Source |
| --- | --- | --- |
| Line following, both drive motors, encoders and IMU | `hw_robot` | [Robot test](src/hwtest/motion/robot.cpp) |
| USB-supervised D2 Water pickup and delivery | `usb_delivery` | [Motor/sensor endpoint](src/delivery/usb_delivery.cpp) |
| Team scan, alignment and stationary pickup | `hw_team` | [Commissioning firmware](src/hwtest/motion/team_robot.cpp) |
| Drive wheels and encoder counts | `hw_wheels` | [Wheel test](src/hwtest/motion/wheels.cpp) |
| Gripper assembly rack motor, one timed move at a time | `hw_arm` | [Rack test](src/hwtest/motion/arm.cpp) |
| Colour sensing and illumination | `hw_color` | [Colour test](src/hwtest/sensors/color.cpp) |
| Ultrasonic distance | `hw_ultrasonic` | [Ultrasonic test](src/hwtest/sensors/ultrasonic.cpp) |
| USB and Bluetooth communication | `hw_link` | [Link test](src/hwtest/connection/link.cpp) |
| Logic tests on the computer | `test` | [Native test suites](test/) |

[config.h](include/config.h) holds the latest team mapping. Drive slots 1 and 2 have negative forward signs. Slot 3 drives the rack, and the two-wire jaws use DC output 4B. Line, sonar, colour and IMU use RJ25 ports 5, 6, 7 and 8 respectively. Confirm actual wiring before movement.

## Build, upload and monitor

Build the selected test from this folder. This step only compiles.

```sh
pio run -e hw_robot
pio test -e test
```

A MegaPi holds one sketch at a time. Uploading another test replaces the installed program. To use the firmware already on the board, open the monitor only. Check the port with `pio device list` if it differs from the Mac port below. Close mBlock or another serial monitor before opening this connection.

```sh
pio device monitor -p /dev/cu.usbserial-2130 -b 115200
```

To deliberately load a specific test, use its environment name and the connected board's port. This example loads the rack test.

```sh
pio run -e hw_arm -t upload --upload-port /dev/cu.usbserial-2130
```

Type `h` for the installed sketch's commands. On `hw_robot`, `v` prints its build and `n` streams the line sensor. Place the robot close to the stripe. For the quickest start, put the left eye over black and the right eye over white. `g` starts line following and `s` stops motion. The `t` key cycles through run durations. Select the shortest duration for the first check.

The Bluetooth console supports custom durations of 0.5–20 s in 0.1 s increments when `v` advertises `TIME100+TURN`. Apply updates the board's in-memory duration without starting motors. The next `t` selects a preset. The 700 ms USB comparison remains separate.

Uppercase `G` follows for the time selected with `t`, then turns left in place to face back along the stripe and stops. Leave room for the robot to rotate. Choose a duration that ends while still tracking the stripe. Losing the stripe early cancels the turn. Use `s` to stop at any point.

With a flat MPU-6050 on port 8, send `c` while stationary after power-up. Keep still until the bias report appears (about two seconds). A successful calibration enables gyro feedback. Check for `gyro ready` in the run message. Smooth `g` and `G` damp yaw on the edge after 700 ms. The two eyes still guide the robot. During the half-turn, `G` slows at 135°, looks for the stripe from 165° to 195° and reports the measured turn. Stale gyro data during rotation stops the turn. The encoder travel limit still applies.

Without calibration the half-turn uses nominal wheel geometry and both encoders. After leaving the stripe it looks for left black and right white between an estimated 150° and 215°, then checks the eyes again after stopping. This requires physical calibration. A missing stripe, encoder fault or timeout stops the attempt. There is no automatic return drive.

When `g` or `G` starts near a stripe, the robot looks for left black and right white. If needed, it turns in place toward +8°, then −8°, then its original heading. The sweep uses a freshly calibrated gyro or an encoder estimate. The target must hold for 40 ms before forward drive. The selected duration starts at that point. Both eyes black, a missed sweep or 1.8 s without acquisition ends the attempt. The physical angles depend on traction and coast. The 700 ms `j` comparison still requires pre-alignment.

For a straight stripe, the default steering preset on `g` reduces small corrections from 10 to 5 PWM per wheel after 700 ms without recovery. The startup message includes `settled soft 5 after 700 ms`. Crossing the stripe or triggering rescue restores normal steering. The short comparison run (`j`) keeps its original settings.

To compare steering offline, run the commands below from this folder. This simplified straight-stripe model uses assumed wheel and sensor geometry. It does not measure the robot or run Webots.

```sh
c++ -O2 -std=c++17 -Iinclude -Isrc tools/compare_steering.cpp -o /tmp/compare_steering
/tmp/compare_steering
```

## Terminal tools and results

- [USB line-sensor readout](tools/check_line_sensor.py) reads the configured line port with the installed `hw_robot` sketch. Install `pyserial` in the Python environment you use for the robot, then run `python tools/check_line_sensor.py /dev/cu.usbserial-2130`.
- [Bluetooth HMI client](tools/hmi_client.py) exercises the team’s production HMI protocol with a compatible sketch. See the [protocol guide](docs/hmi_protocol.md) for setup and commands.
- [Saved bench results](tests/results/) contain the team's dated measurements. The firmware's live monitor logs go to `logs/`.


## Offline-ready images

[Open Robot Comparison.command](../../Deliverables/ColonyAFIS_Control/Open%20Robot%20Comparison.command) opens the operator menu. Option 8 runs the offline checks. Option U deliberately installs a selected image from [firmware](firmware/). The physical assembly, wheel calibration and gripper measurements are covered in the [commissioning guide](../../Deliverables/ColonyAFIS_Control/Commissioning.md).

To regenerate the three images with the Arduino IDE and Makeblock library already installed on this Mac, run `python3 tools/build_images.py` from this folder. This is a build-only step. With PlatformIO use `python3 tools/build_images.py --pio /path/to/pio`. The build records source and image digests in `firmware/manifest.json`.
