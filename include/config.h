#pragma once
// ColonyAFIS - every tunable number lives here, in one place.
// Units: cm, seconds, degrees unless stated. "TBD" = replace when the real robot exists.

#include <stdint.h>

// The robot's mechanical dimensions (size, wheels, arm, sensor positions) live in their own
// file, owned by the mechanical designer. They are part of cfg like everything else.
#include "robot_design.h"

namespace cfg {

// ---------- Firmware identity ----------
// A macro, not a constexpr array, so the robot can print it with F(...) and keep it in flash
// instead of SRAM.
#define CFG_FW_VERSION "0.2.0"

// ---------- Serial / Bluetooth ----------
constexpr uint32_t SERIAL_BAUD = 115200;   // USB serial monitor
// Bluetooth: Makeblock dual-mode module in the MegaPi's onboard wireless socket, Android phone.
// Desk test 1 (hw_link, 26 Nov 2026): the module's bytes arrive on Serial3 as clean text at 115200.
// While no phone is connected the module answers what it receives with "ERROR01" (it reads it as
// setup commands), so the code must never echo unknown Bluetooth bytes back to Bluetooth.
constexpr uint8_t  BT_SERIAL_PORT = 3;      // Serial3 = pins 14/15 (confirmed)
constexpr uint32_t BT_BAUD        = 115200; // confirmed

// ---------- MegaPi sensor ports (RJ25 sockets 5-8 on the "MegaPi Shield for RJ25") ----------
// Fixed board wiring, from Makeblock's MeMegaPi.cpp (mePort table): each port has two signal pins.
// Port 5 = 16/17 (also Serial2), 6 = A8/A9, 7 = A10/A11, 8 = A13/A12. Arduino Mega: A0 = 54.
constexpr uint8_t MEGAPI_PORT_PIN1[9] = {0, 0, 0, 0, 0, 16, 62, 64, 67};  // index = port number
constexpr uint8_t MEGAPI_PORT_PIN2[9] = {0, 0, 0, 0, 0, 17, 63, 65, 66};

// ---------- Side ultrasonic (Me Ultrasonic, one signal pin = the port's second pin) ----------
// Desk test 4 (27 Nov 2026): port 6, signal on its second pin (63 = A9); on port 6 again now, see below. Measured 10.2 cm at 10 cm
// and 30.0 cm at 30 cm. Port 5 (the shield's serial port, via its 2x2 socket) gave no echo on either
// pin: 15-23 us blips at 10 cm, pin 17 resting HIGH. Suspect the 2x2 corner of the shield.
// 30 Nov 2026: on the assembled robot it was plugged into port 7 (Munad); port 6 now has the IMU.
// 4 Dec 2026: port 7 now has the line follower. 9 Dec 2026 (Munad): ultrasonic on port 8 (pin 66) in the
// morning, then on port 6 (signal on its second pin, 63 = A9) for the afternoon runs (IMU moved to port 5).
// 0 = not plugged in: hw_robot never pings, hw_ultrasonic refuses to build.
constexpr uint8_t  US_PORT          = 6;
constexpr uint8_t  US_PIN           = MEGAPI_PORT_PIN2[US_PORT];
constexpr uint16_t US_MAX_CM        = 60;    // farther echoes count as "no echo"
constexpr uint32_t US_TIMEOUT_US    = US_MAX_CM * 58UL + 200UL;  // 3680 us: the longest a read may block
constexpr uint16_t US_DESK_PERIOD_MS = 50;   // desk test 4: 20 readings a second
constexpr uint8_t  US_STEP_SAMPLES  = 5;     // readings per ruler position in step mode (median kept)
constexpr float    US_STEP_CM       = 1.0f;  // ruler step between positions in step mode

// ---------- SCAN: cube or robot by apparent width (src/core/scan.h; desk test 4, tests/results/2026-11-27_ultrasonic.csv) ----------
// Desk test 4, sensor still: a 3 cm cube looks 6-9 cm wide at 8-14 cm; a 16 cm flat object looks ~23 cm
// wide at 10 cm (the echo reaches ~3.5 cm past each end). Edge readings come out up to ~5 cm too long.
// 9 Dec 2026 on the robot, driving (tests/results/2026-12-09_cube_scan.csv): a cube at 11.5-12 cm looked
// 8.5 cm wide; objects at 19-20 cm looked 10.8 and 13.9 cm wide, and one of them was a box much bigger
// than a cube. The first rule (subtract the beam's widening, 2 x distance x 0.25 = 10 cm at 20 cm) stopped
// at both. A cube can be anywhere in the deposit, up to ~20 cm from the sensor (Munad, 9 Dec).
// Later runs: cubes at 18-20 cm looked 9.5-12.7 cm wide, mostly because of their edge readings (2-4 cm
// farther than the cube); a box's flat face reads the same distance all along. So the cube test uses the
// CORE width (readings within 3 cm of the distance): cubes 7.5-11.0 cm at 18-21 cm, 5.5-9.9 cm nearer;
// the box 12-14 cm. A tilted cube far away answers only now and then (FAINT start below) or not at all.
constexpr uint16_t SCAN_PERIOD_MS        = 50;     // desk test 4's rate; ~1.05 cm apart at PWM 140
constexpr float    SCAN_MIN_VALID_CM     = 3.0f;   // plan: shorter readings are not trusted
constexpr float    SCAN_MAX_CM           = 25.0f;  // farther: not in the deposit (room, other robot's side)
constexpr uint8_t  SCAN_START_READINGS   = 2;      // plan: an object starts after 2 readings that count...
constexpr uint8_t  SCAN_START_GAPS       = 1;      // ...with 1 miss allowed between (9 Dec: a cube's echo
                                                   //    came back only every other reading)
constexpr uint8_t  SCAN_WEAK_HITS        = 3;      // or FAINT: 3 readings that count within 8 readings,
constexpr uint8_t  SCAN_WEAK_WINDOW      = 8;      //   all within 3 cm of each other (9 Dec: a tilted cube
constexpr float    SCAN_WEAK_SPREAD_CM   = 3.0f;   //   at 22 cm answered 23.4 . . 22.9 . . . 21.8 21.3)
constexpr uint8_t  SCAN_END_MISSES       = 3;      // plan: and ends after 3 misses in a row
constexpr float    SCAN_CORE_BAND_CM     = 3.0f;   // core width: readings at most 3 cm beyond the distance
constexpr float    SCAN_CENTER_BAND_CM   = 2.0f;   // cube centre: tighter band so grazing cone edges don't shift stop x
constexpr float    SCAN_NOISE_MAX_CM     = 4.0f;   // width seen below this: stray echoes (cube: 6-9)
constexpr uint8_t  SCAN_SOLID_HITS       = 3;      // ...unless this many echoes agree within the core band (15 Dec: cubes
                                                   //    with 3-4 echoes over 2.5-4.0 cm were ignored)
constexpr float    SCAN_CUBE_MAX_CM      = 11.0f;  // core width up to this at 12 cm: CUBE (cube 8.5; box 13.8)
constexpr float    SCAN_CUBE_REF_CM      = 12.0f;  // the distance SCAN_CUBE_MAX_CM is for
constexpr float    SCAN_CUBE_GROW_PER_CM = 0.10f;  // cube limit +0.10 cm per cm farther: 11.8 cm at 20 cm
constexpr float    SCAN_ROBOT_MIN_CM     = 18.0f;  // from this: ROBOT (16 cm ruler: 23); between: OBSTACLE
constexpr float    SCAN_CUBE_MAX_DIST_CM = 22.0f;  // farther: FAR, never a cube (cubes up to ~20 cm away)

// ---------- Gripper line-up after a CUBE (src/core/align.h; hw_robot key j) ----------
// The robot drives (encoders) until the middle of the gripper jaws is level with the cube's middle:
//     target = cube middle (scan) + GRIP_BEHIND_US_CM
// Munad, 9 Dec 2026: the jaws' middle is ~8 cm behind the ultrasonic's middle (the point between its
// two eyes). robot_design.h says 7 (ULTRASONIC_X_CM - ARM_X_CM): this is the measured value.
// Tune it with a ruler after a line-up: jaws' middle d cm AHEAD of the cube's middle (farther along
// the driving direction) -> make it d smaller; d cm short of it -> make it d bigger.
// The real distance is 8 and nothing moved (AlHaitham, 16 Dec). 6 was a calibration: the 15-16 Dec auto-tests
// used it. If the line-up now ends ~2 cm too far along the line, 6 was making up for an error in the scan.
// 16 Dec: 8, then 7, then 6 again (AlHaitham): with 7 the cube was at the edge of the jaws.
// Then 8 again, the real distance: with 6 the robot stopped with the cube still ahead of the jaws.
constexpr float    GRIP_BEHIND_US_CM  = 8.0f;
constexpr bool     ALIGN_DEFAULT      = true;   // j switches it (off: stop where the scan decided, as before)
constexpr uint8_t  ALIGN_PERIOD_MS    = 10;     // check the position 100 times a second
constexpr float    ALIGN_TOLERANCE_CM = 0.5f;   // close enough (a cube is 3 cm, the jaws are wider)
constexpr int16_t  ALIGN_PWM          = 90;     // a move: this PWM request, both wheels (+ forward / - back)...
constexpr int16_t  ALIGN_SLOW_PWM     = 60;     // ...this one for its last ALIGN_SLOW_ZONE_CM
constexpr float    ALIGN_SLOW_ZONE_CM = 2.0f;
constexpr float    ALIGN_COAST_CM     = 0.3f;   // first guess of the roll-on after a cut (then learned)
constexpr float    ALIGN_MIN_MOVE_CM  = 0.1f;
constexpr int16_t  ALIGN_BOOST_PWM    = 20;     // robot not moving for ALIGN_STALL_MS: +20 PWM...
constexpr int16_t  ALIGN_MAX_PWM      = 170;    // ...up to this
constexpr uint16_t ALIGN_STALL_MS     = 400;
constexpr float    ALIGN_STILL_CM     = 0.05f;  // less than 1 encoder pulse in ALIGN_STILL_MS: stopped
constexpr uint16_t ALIGN_STILL_MS     = 150;
constexpr uint8_t  ALIGN_MAX_MOVES    = 5;      // then give up (and say so)
constexpr uint16_t ALIGN_TIMEOUT_MS   = 6000;
constexpr float    ALIGN_MAX_CM       = 12.0f;  // a target farther than this is a mistake: don't move

// ---------- Straighten after the line-up (hw_robot key y; same src/core/align.h, in degrees) ----------
// The robot zig-zags on the line's edge, so it stops a few degrees off the line, and the arm reaches
// ~18 cm sideways: 5 deg off = the jaws ~1.6 cm along the line. 10 Dec logs (wheel requests): up to
// ~8 deg at the stop, mostly turned right = jaws ahead. The line's direction = the robot's mean
// heading (wheel encoders) over the last 1.5 s of following; the robot turns on the spot back to it.
constexpr bool     STRAIGHTEN_DEFAULT   = true;
constexpr uint8_t  LINE_DIR_PERIOD_MS   = 50;     // a heading sample while following...
constexpr uint8_t  LINE_DIR_SAMPLES     = 30;     // ...the line's direction = the mean of the last 30 (1.5 s)
constexpr uint8_t  LINE_DIR_MIN_SAMPLES = 6;      // fewer (followed too briefly): don't straighten
constexpr uint16_t LINE_DIR_SKIP_MS     = 500;    // not the first 0.5 s after the line is found (still turning onto it)
// 17 Dec (AlHaitham: the corrections cost time and spoil more than they fix): only when it is off by more than
// this. In 31 line-ups of 14-16 Dec the robot was 1.4 deg off (median), and more than 4 deg once.
constexpr float    STRAIGHTEN_MIN_DEG   = 4.0f;
constexpr float    TURN_TOLERANCE_DEG   = 2.0f;   // close enough (1 deg = 0.3 cm at the jaws 18 cm away); 1.0 until 17 Dec
constexpr int16_t  TURN_PWM             = 62;     // turning on the spot: left wheel -PWM, right +PWM...
constexpr int16_t  TURN_SLOW_PWM        = 52;     // ...this for the last TURN_SLOW_ZONE_DEG
constexpr float    TURN_SLOW_ZONE_DEG   = 5.0f;
constexpr float    TURN_COAST_DEG       = 0.5f;   // small roll-on after gyro-braked cut (then learned)
constexpr int16_t  TURN_BRAKE_PWM       = 65;     // brief reverse brake pulse on cut to kill freewheel coast
constexpr float    TURN_BRAKE_STOP_DPS  = 8.0f;   // stop braking once gyro spin rate drops below this (deg/s)
constexpr uint16_t TURN_BRAKE_MAX_MS    = 50;     // hard safety cap on brake pulse duration (ms)
constexpr float    TURN_MIN_MOVE_DEG    = 0.3f;
constexpr float    TURN_STILL_DEG       = 0.2f;   // less than 1 encoder pulse (0.24 deg) in ALIGN_STILL_MS: stopped
constexpr float    TURN_MAX_DEG         = 20.0f;  // more off than this: the line's direction must be wrong, don't turn

// ---------- Colour sensor (Makeblock Me Color Sensor V1.0 = ROHM BH1745, I2C) ----------
// Needs a port with a white (I2C) patch: 6, 7 or 8. The port's two plain pins switch the board
// (Makeblock MeColorSensor.cpp): S1 = pin 1, HIGH = white LEDs on; S2 = pin 2, LOW = sensor powered.
// 27 Nov 2026: port 8. 9 Dec: unplugged. 10 Dec (Munad): plugged into PORT 5, the closest to the
// gripper it rides on, but port 5 has no I2C (white) wires, so it could not answer there (the IMU did
// not answer on port 5 either). Then (Munad, 10 Dec) ports 5 and 7 swapped: colour sensor on PORT 7,
// line follower on port 5. hw_color refuses to build while it shares US_PORT.
constexpr uint8_t  COLOR_PORT       = 7;
constexpr uint8_t  COLOR_LED_PIN    = MEGAPI_PORT_PIN1[COLOR_PORT];   // port 7: 64
constexpr uint8_t  COLOR_POWER_PIN  = MEGAPI_PORT_PIN2[COLOR_PORT];   // port 7: 65, LOW = on
constexpr uint8_t  COLOR_I2C_ADDR   = 0x38;
constexpr uint16_t COLOR_PERIOD_MS  = 200;    // the chip measures every 160 ms; read a little slower
constexpr uint8_t  COLOR_SAMPLES    = 20;     // plan: each cube and card read 20 times
constexpr uint8_t  COLOR_SETTLE_READS = 2;    // after switching the LEDs or gain, skip 2 readings (400 ms):
                                              // the chip's measurement running at the switch is mixed
constexpr uint32_t I2C_TIMEOUT_US   = 3000;   // a stuck I2C bus gives up instead of hanging the loop
// Distance sweep (30 Nov 2026, tests/results/2026-11-30_color_distance.csv, no light shield): the cubes'
// fingerprints are furthest apart at 1 cm, still well apart at 1.5 cm, limit 2 cm; from 3 cm the room light wins.
// Territory cards (tests/results/2026-11-30_color_card_height.csv): also best at 1 cm; yellow-orange is the
// closest pair, and at 3 cm orange-red and green-black run together.
// The sensor face must be this far from the cube face, and this high above the card (a mechanical requirement).
constexpr float    COLOR_READ_DIST_BEST_CM = 1.0f;
constexpr float    COLOR_READ_DIST_MAX_CM  = 1.5f;
// Cube colours (hw_robot's pick, src/core/color_id.h). Fingerprint = r, g, b = R/C, G/C, B/C (the colour
// without the brightness), from the 30 Nov sweep above: the cubes at 1 cm, gain x1, LEDs on, and NONE =
// nothing in front (room light). A reading is a cube when its nearest fingerprint is a cube's and it is
// within COLOR_MAX_DIST of it. With these, yellow shows from ~2 cm, blue and red from ~1.5 cm, nothing at 3 cm.
constexpr float    COLOR_REF_YELLOW[3] = { 7.10f, 9.86f,  1.23f};
constexpr float    COLOR_REF_BLUE[3]   = { 2.88f, 8.93f, 10.99f};
constexpr float    COLOR_REF_RED[3]    = {12.98f, 2.85f,  1.43f};
constexpr float    COLOR_REF_NONE[3]   = { 5.89f, 8.06f,  2.98f};
constexpr float    COLOR_MAX_DIST      = 3.0f;
constexpr uint16_t COLOR_MIN_C         = 20;     // darker than this (LEDs off, sensor covered): none
// LED method (what hw_robot's pick and C use since 10 Dec; src/core/color_id.h classifyLed): gain x16,
// the LEDs switched on / off after every measurement, each measurement paired with the one before:
// on minus off = only our own LED light back, the room light cancels. Why: on 10 Dec the sensor read
// the cubes from ~3-4 cm (Munad) and, LEDs always on, saw yellow but not blue. 30 Nov at 4 cm, x16: LED
// light back (clear) yellow card 554, red 210, black 65; the blue cube sends back ~1/4 of yellow's.
constexpr uint8_t  COLOR_GAIN_BITS     = 0x02;   // MODE_CONTROL2 gain: 0x00 x1, 0x01 x2, 0x02 x16
constexpr float    COLOR_MIN_LED_C     = 40.0f;  // less LED light back (clear, x16): nothing in front
constexpr float    COLOR_MAX_LED_DIST  = 3.5f;   // farther from every cube fingerprint: not a cube
constexpr uint8_t  COLOR_POLL_MS       = 5;      // ask the chip "new measurement?" (VALID bit) this often
constexpr uint16_t COLOR_VALID_WAIT_MS = 250;    // no VALID for this long: read anyway (160 ms per measurement)
// The BACKGROUND: the LED light back while nothing is in front yet (on the desk R, G, B, C about 3500,
// 5700, 3700, 500: as much as a cube), averaged over the first readings of the reach (once the arm is
// PICK_LOOK_FROM_PULSES out), or of C live. It is NOT taken off: a cube in front hides part of it, and
// subtracting it lost blue (10 Dec evening). Each reading is fitted as part background + a cube colour
// (color_id.h classifyMix); the limits below were set on that day's log (blue, yellow, red picks).
constexpr uint8_t  COLOR_BASE_READINGS = 2;
// The plain mat's background (LED on minus off, gain x16; mean of 4 searches on 18 Dec, logs/device-monitor-261218-020509.log: they
// were within 8 % of each other in colour). A background measured while searching must look like it, else this one is used: taken
// over a blue cube the mat came out "yellow" and the arm went to the mat (2 runs); over a deposit's edge line it was 3-5x brighter.
constexpr float    COLOR_MAT_BASE[4]   = {4643.0f, 7970.0f, 5244.0f, 846.0f};
constexpr float    COLOR_MAT_RATIO_TOL = 0.15f;  // R/C, G/C, B/C within 15 % (the mat: 8 %; over the cube's edge: 31 %)
constexpr float    COLOR_MAT_C_LOW     = 0.6f;   // C within 0.6..1.6 x the mat's (the edge line: 2.7-5.2 x)
constexpr float    COLOR_MAT_C_HIGH    = 1.6f;
// No background after this long (from when it was wanted), or a SATURATED reading meanwhile: something bright is under the sensor,
// so the mat's stored background is used. 18 Dec (AlHaitham): a yellow cube right under the sensor saturates it (G 64909), every
// reading was refused, and the robot stood blinking until the side search's 8 s limit ("a step took too long"); a close cube 2.5 s.
constexpr uint16_t COLOR_BASE_WAIT_MS  = 1000;
constexpr float    COLOR_MAX_MIX_ERR   = 0.12f;  // worse fit (relative error) = not a cube (cubes 0.01-0.11)
constexpr float    COLOR_MIN_MIX_RATIO = 1.8f;   // the next colour must fit this many times worse (cubes 1.9+)
constexpr float    COLOR_MIN_CUBE_C    = 120.0f; // less clear light from the cube = not one (cubes 120-1600)

// ---------- IMU (Me 3-Axis Accelerometer and Gyro = MPU-6050, I2C 0x68) ----------
// 9 Dec 2026 (Munad): moved from port 6 to port 5, where it did NOT answer (port 5 has no I2C wires).
// 10 Dec (Munad): moved to port 8 (I2C). It needs port 6, 7 or 8 (the number is only for messages).
constexpr uint8_t  IMU_PORT         = 8;
constexpr uint8_t  IMU_I2C_ADDR     = 0x68;
constexpr uint8_t  IMU_DLPF_CFG     = 3;      // plan: on-chip low-pass 44 Hz
constexpr float    IMU_GYRO_LSB_PER_DPS = 65.5f;    // +-500 deg/s range (datasheet)
constexpr float    IMU_ACC_LSB_PER_G    = 16384.0f; // +-2 g range (datasheet)
constexpr uint16_t IMU_PERIOD_MS    = 10;     // read and integrate the gyro 100 times a second
constexpr uint16_t IMU_BIAS_SAMPLES = 200;    // gyro bias = average of 2 s standing still

// ---------- Line follower (Me Line Follower V2.2: two digital outputs, 0 = black, 1 = white) ----------
// Desk test 1 Dec 2026 on port 5: works, reads a 1 cm line (both eyes black when centred).
// 4 Dec 2026, robot complete (Munad): port 7, at the ball end, about 2 cm above the mat.
// Measured 8 Dec (Munad): eyes 12 cm ahead of the point between the wheels, 1.3 cm to the right,
// about 1 cm apart, 1.5 cm above the mat.
// 10 Dec (Munad): moved to PORT 5 (swapped with the colour sensor, which needs port 7's I2C). Port 5
// is the shield's serial port: fine for the line follower's two inputs (desk test 1 Dec), but the
// ultrasonic got no echo there (27 Nov). S1 / S2 are the module's own outputs: same eyes on any port.
constexpr uint8_t  LINE_PORT        = 5;
constexpr uint8_t  LINE_PIN_S1      = MEGAPI_PORT_PIN1[LINE_PORT];   // 16
constexpr uint8_t  LINE_PIN_S2      = MEGAPI_PORT_PIN2[LINE_PORT];   // 17
// Which eye is S1. Left/right = as seen standing behind the robot (wheel end), looking towards the
// ball. The 4 Dec n test said "line under the left eye -> S1 = 0", but that left was most likely
// seen from the front. The line following runs of 4 Dec (logs/device-monitor-261204-164837.log)
// show the opposite: while the robot turned left (IMU heading going up, front swinging left) the
// line slid from S2 to S1, i.e. towards the robot's right, so S1 is the RIGHT eye.
constexpr bool     LINE_S1_IS_LEFT  = false;
// Same test: with the line between the eyes both read white, and sliding from one eye to the
// other passes through white-white (0.44 s), so the eyes are farther apart than the 1 cm line.
constexpr bool     LINE_EYES_WIDER_THAN_LINE = true;

// ---------- Motor slots (MegaPi encoder drivers, MeEncoderOnBoard) ----------
// The front is the ball (caster) end; the drive wheels are at the rear. Left/right = as seen
// standing behind the robot, looking towards the ball.
// 4 Dec 2026 (robot complete): left wheel in slot 2, right in slot 1. 8 Dec, after the second
// motor change, hw_robot key 1 (slot 2) turned the RIGHT wheel and key 2 (slot 1) the LEFT one
// (Munad, logs/device-monitor-261208-144818.log): the cables were swapped, so now
// left = slot 1, right = slot 2. Keys 1 (left) and 2 (right) check it.
constexpr uint8_t  DRIVE_LEFT_SLOT  = 1;
constexpr uint8_t  DRIVE_RIGHT_SLOT = 2;
constexpr uint8_t  ARM_SLOT         = 3;      // rack-and-pinion arm motor, under the body (Munad, 30 Nov)
// Arm motor in slot 3 confirmed again by Munad, 4 Dec 2026 (desk test hw_arm).
// Arm direction (Munad, 10 Dec, hw_robot key 3): a positive PWM moves the arm OUT (away from the
// body); its encoder counts up then (9 Dec logs).
constexpr int8_t   ARM_OUT_SIGN     = 1;
// Arm travel: the INNER end is a hard stop; the OUT end has none, so OUT moves are cut at the limit.
// Since the LONGER RACK (14 Dec 2026) the limit is 1300 pulses from the inner end, and the rack still
// has some travel left there (AlHaitham, 15 Dec). The old rack: ~850 pulses (10 Dec, limit 840).
// 16 Dec: the retracted arm sits 3.4 cm farther in, same travel (AlHaitham): the limit stays 1300, so the arm reaches 3.4 cm less.
constexpr int16_t  ARM_OUT_MAX_PULSES    = 1300;   // OUT limit from the inner end
constexpr int16_t  ARM_STOP_EARLY_PULSES = 10;    // cut the power this early: it rolls on 2-3 pulses
// 10 Dec (Munad): driving the arm INTO its inner end (homing on it, retracting until it stalls) damages
// the hardware. So nothing homes on it: 0 = the arm at start-up or at key 9 ("it is in now"), and 0
// moves along whenever the arm goes farther in. The pick stops ARM_IN_STOP_PULSES (+ margin) before
// 0. The e key is NOT cut (Munad, 10 Dec: the arm cannot be pushed in by hand), so it is up to the
// person pressing it. If 0 is not really the inner end, the OUT limit is off by as much: bring the
// arm fully in first.
constexpr uint8_t  ARM_IN_PWM            = 100;   // IN moves, e and the pick (it moved at 100 on 9 Dec)
constexpr int16_t  ARM_IN_STOP_PULSES    = 20;    // the pick's IN moves are cut this far out (it rolls on 2-3 pulses)
// Gripper jaws: a plain DC motor, 2 wires, on one of the 2-wire DC outputs next to the driver slots
// (Munad, 10 Dec: "below slot 4", label not known). Each slot's driver has two channels, A and B;
// B is the channel of the slot's encoder-motor socket (wheels in slots 1 and 2, arm in slot 3), so
// the free outputs are 4A, 4B, 1A, 2A, 3A. Pins from Makeblock's MeMegaPi.cpp (megapi_dc_Port):
// direction 1, direction 2, PWM (A2 = 56 ... A5 = 59). hw_robot key 6 tries the next one.
// 10 Dec photo: the gripper plug is in the green terminal under PORT4, and slot 4 has NO driver module
// yet: nothing can drive it until one (like slots 1-3) is plugged in.
// Driven with digitalWrite / analogWrite only: Makeblock's MeMegaPiDCMotor class would change the
// PWM timers the wheels use (unequal wheels again, see setup() in hw_robot).
constexpr uint8_t  DC_OUT_COUNT = 5;
constexpr char     DC_OUT_NAME[DC_OUT_COUNT][3] = {"4A", "4B", "3A", "2A", "1A"};
constexpr uint8_t  DC_OUT_DIR1[DC_OUT_COUNT]    = {57, 59, 47, 40, 33};
constexpr uint8_t  DC_OUT_DIR2[DC_OUT_COUNT]    = {56, 58, 48, 41, 32};
constexpr uint8_t  DC_OUT_PWM[DC_OUT_COUNT]     = { 4,  5,  6,  7, 11};
// 10 Dec (Munad, driver module now in slot 4): the first push of logs/device-monitor-261210-142909.log,
// +PWM on 4B, opened the jaws a little. So: output 4B, and +PWM = OPEN.
constexpr uint8_t  GRIP_DC_OUT      = 1;      // index in the table above: 4B
constexpr int8_t   GRIP_CLOSE_SIGN  = -1;     // -PWM closes the jaws
// Sign that makes each wheel roll the robot FORWARD (towards the ball) for a positive request.
// 8 Dec 2026, second pair of new motors, hw_robot keys 1 and 2 (Munad): a positive PWM rolls both
// wheels AWAY from the ball (backwards). Encoders count up for a positive PWM on both.
// PWM 140 for 0.7 s, one wheel at a time: slot 2 441-458 pulses, slot 1 443-445
// (logs/device-monitor-261208-133721.log); later slot 2 386-403, slot 1 443-457 (...-134946.log);
// 14:48: slot 2 (right wheel) 321-329, slot 1 (left wheel) 386-390 (...-144818.log).
// f on the floor, both wheels (13:57): slot 2 420 pulses/s, slot 1 490.
// The signs hold whichever wheel is in which slot: both motors roll backwards for +PWM.
constexpr int8_t   DRIVE_LEFT_SIGN  = -1;
constexpr int8_t   DRIVE_RIGHT_SIGN = -1;

// ---------- Robot desk test (hw_robot) ----------
// Speed for every hw_robot motor key and for line following (a faster, d slower), of 255.
// 30 Nov: slot 2 wheel starts at 80, slot 1 not (then at 8 kHz). 4 Dec line following at 100:
// the inner wheel of a turn got 65 and stalled, so the robot barely turned. At 140 it gets 105.
constexpr uint8_t  HW_PWM_START     = 140;
constexpr uint8_t  HW_PWM_STEP      = 20;     // a faster, d slower
constexpr uint8_t  HW_PWM_MIN       = 60;
constexpr uint16_t HW_RUN_MS        = 700;    // every wheel command stops by itself after this (short: to see the direction)
constexpr uint16_t HW_NUDGE_MS      = 400;    // the arm runs only this long: it may hit the end of the rack
// Arm (3 out / e in) and gripper (4 / 5) keys: their own power, not the driving speed (m, a, d).
// 9 Dec: the arm moved at PWM 100, ~140 encoder pulses/s.
constexpr uint8_t  HW_ARM_PWM       = 120;
constexpr uint8_t  HW_GRIP_PWM      = 120;
constexpr uint16_t HW_GRIP_MS       = 300;    // one gripper push: short, the jaws may close on something
// Fully open -> fully closed took 9 pushes of 300 ms at PWM 120 (Munad, 10 Dec,
// logs/device-monitor-261210-143219.log) = 2.7 s. The jaws have no sensor, so hw_robot COUNTS how far
// they are closed (ms closing minus ms opening: 0 = fully open ... GRIP_TRAVEL_MS = fully closed) and
// 8 and the pick never open them more than that. Why: on 10 Dec (logs/device-monitor-261210-153636.log)
// every pick opened them for 3 s even when they were open already, pushing them past fully open.
// At start-up the jaws are taken as fully CLOSED (since 15 Dec: open, they get in the ultrasonic's way).
// 16 Dec (AlHaitham): after a hardware change they only close to 70-75 % of that: 2.0 s = 74 %. 100 % closed is
// now this new end.
constexpr uint16_t GRIP_TRAVEL_MS   = 2000;
// The pick closes the jaws this long, from fully open, on the cube. 10 Dec (logs/device-monitor-
// 261210-154552.log): 1.8 s closed on the cube but did not hold it (Munad: "needs to close more").
// Now the whole travel: the jaws stop on the cube and the motor squeezes it for the rest.
constexpr uint16_t GRIP_ON_CUBE_MS  = GRIP_TRAVEL_MS;
// After closing on a cube, the count is set to where the jaws TOUCH it (not the whole close time: the
// rest was squeezing, the jaws did not move), so the next opening stops at fully open, never past.
// Not counted yet; 1.8 s did not hold the cube, so they touch at 1.8 s or later: 1.8 s is on the safe
// side (the next opening may stop a little short of fully open, never past it). To count it: from fully
// open, with a cube between the jaws, the number of 4 pushes (0.3 s) until they touch it.
// 16 Dec: the travel got shorter, so this did too, by the same share (a guess): 1350.
constexpr uint16_t GRIP_TOUCH_CUBE_MS = 1350;
constexpr uint16_t HW_REPORT_MS     = 100;    // status line period while something moves

// ---------- Pick a cube (hw_robot: 0 = now, P = after each cube line-up; src/core/pick.h) ----------
// Arm IN to its inner end + jaws OPEN, arm OUT slowly until the colour sensor sees a cube colour (stop,
// look again still), then PICK_EXTRA_CM farther (the sensor is ahead of the jaws' middle),
// jaws CLOSE, arm IN, and line following again.
constexpr bool     PICK_DEFAULT        = true;   // P switches it
constexpr uint8_t  PICK_REACH_PWM      = 100;    // arm OUT while looking: ~150 pulses/s (9 Dec), slow so it stops in time
// Arm speed where nothing has to be looked for (AlHaitham, 17 Dec: faster), both ways, pick and place. The last
// ARM_SLOW_PULSES stay at the slow speed: it must not roll past the OUT limit or into its inner end.
constexpr int16_t  ARM_FAST_PWM        = 160;
constexpr int16_t  ARM_SLOW_PULSES     = 100;
constexpr uint16_t PICK_CONFIRM_MS     = 500;    // stopped at the first sight: the first on/off pair after this
                                                 // decides (both its measurements made with the arm still)
constexpr uint16_t PICK_STUCK_MS       = 400;    // arm going OUT, no encoder pulse this long: stuck
constexpr uint16_t PICK_PHASE_MAX_MS   = 8000;   // the whole stroke takes ~6 s at PWM 100
constexpr int16_t  PICK_LIMIT_MARGIN   = 10;     // the pick stops this far inside the OUT limit (the guard in loop() cuts there)
// Closer in than this, the sensor may see the robot's own blue parts. Was 60; since 16 Dec the sensor starts
// 1 cm farther in (arm 3.4 cm in, sensor 2.4 cm forward on it), so 56 pulses more (0.6 cm).
constexpr int16_t  PICK_LOOK_FROM_PULSES = 116;
// After the cube is seen: how much farther the arm goes. The colour sensor is ahead of the jaws'
// middle, along the arm. With the sensor moved on 16 Dec it comes over the cube ~3.5 cm before the cube is in the
// middle of the jaws (AlHaitham, on the robot; 3 + 2.4 = 5.4 was calculated before and was too much).
// X cycles the choices to tune it on the robot.
// cm -> pulses, measured by AlHaitham with a ruler on 17 Dec: 10.7-11 cm = 1034 pulses out, 1017 in. (56 was a guess before:
// the choices called 4.5, 5.5, 6.5, 7.5 cm until then were really these. The pulses stay the same.)
constexpr float    ARM_PULSES_PER_CM   = 95.0f;
constexpr uint8_t  PICK_EXTRA_CHOICES  = 4;
constexpr float    PICK_EXTRA_CM[PICK_EXTRA_CHOICES] = {2.6f, 3.2f, 3.8f, 4.4f};
constexpr uint8_t  PICK_EXTRA_DEFAULT  = 2;      // 3.8 cm: with 2.6 the jaws only just gripped the cube (AlHaitham, 16 Dec)
constexpr uint16_t PICK_PERIOD_MS      = 10;
constexpr uint16_t PICK_REPORT_MS      = 200;    // P line while picking
// Soft-start the arm motor during picking (reduces sudden reaction torque twisting the robot around Z):
// ramp arm PWM by this step every PICK_PERIOD_MS (10 ms -> 0..100 in 200 ms); stops and reversals cut to 0 at once.
constexpr int16_t  PICK_ARM_RAMP_PWM    = 5;
// Gentle IMU yaw correction while the arm is extending (REACH / EXTRA):
// snapshots IMU heading when extension starts; if orientation shifts past trigger deg,
// fires one short gentle spin pulse and pauses to settle (no continuous swaying).
// OFF since 17 Dec (AlHaitham): the nudges moved the robot while the arm reached, at the pick and the drop.
constexpr bool     PICK_YAW_HOLD        = false;
constexpr float    PICK_YAW_TRIGGER_DEG = 0.8f;   // correct once IMU shifts by this many deg
constexpr int16_t  PICK_YAW_NUDGE_PWM   = 58;     // gentle spin PWM
constexpr uint16_t PICK_YAW_NUDGE_MS    = 30;     // short micro-nudge duration
constexpr uint16_t PICK_YAW_SETTLE_MS   = 150;    // pause after each pulse before checking IMU again

// ---------- Side search: where a tilted cube really is (src/core/side_search.h): the standard pick since 17 Dec ----------
// After the ultrasonic found a cube: on to the far end, arm out just short of it, then slowly back under the colour sensor.
// Far end, past the place heard: 2 cm for the nearest possible cube, 6 cm for the farthest (AlHaitham, 17 Dec; 9, then 7-8 were too
// much). The deposit's near and far edges are 3 and 23 cm from the ultrasonic. If the colour is already strongest there, the cube
// is farther ahead, and only then the robot looks farther, at most SIDE_MORE_CM (2 of 7 picks had it 6.0 and 6.6 cm ahead).
// The cube's middle is this much farther along the line than the scan says. 17 Dec evening (logs hmi-...T221537 and T225432): the side
// search found all 8 blue cubes 2.6-5.4 cm (mean 3.6) farther along; in the afternoon 1-4 cm before it. Something changed in between
// (the ultrasonic hears an echo at ~9-10 cm on almost every reading since then): check how far the ultrasonic is ahead of the jaws.
constexpr float    SCAN_CUBE_LATER_CM   = 3.5f;
constexpr float    SIDE_AHEAD_NEAR_CM   = 2.0f;
constexpr float    SIDE_AHEAD_FAR_CM    = 6.0f;
constexpr float    DEPOSIT_NEAR_US_CM   = 3.0f;
constexpr float    DEPOSIT_FAR_US_CM    = 23.0f;
constexpr float    SIDE_MORE_CM         = 4.0f;
// The moment the strength no longer rises (less than SIDE_RISE x the reading before), the robot is in front of the cube and the arm
// goes out (AlHaitham, 17 Dec; before: at 50 %, then 75 % of the peak). Old logs: 400-1200 over a blue cube, 120-200 at its edge,
// and there it can double from one reading to the next with nothing moving. So flat counts only from SIDE_FLAT_FROM on.
constexpr float    SIDE_RISE            = 1.05f;
constexpr float    SIDE_FLAT_FROM       = 250.0f;
// A reading is ~0.3 s old and the robot rolls on: in the simulation it stops 1.3-2.8 cm past the middle, and the jaws forgive
// ~1.75 cm. Farther off than this, the wheels bring it back WHILE the arm goes out. 99 = never.
constexpr float    SIDE_LINEUP_MIN_CM   = 1.0f;
constexpr float    SIDE_SLOW_CM         = 1.5f;   // the last cm at SIDE_BACK_PWM: no rolling on past the far end
constexpr float    SIDE_BEHIND_CM       = 8.0f;   // give up this far before the place the ultrasonic gave
constexpr int16_t  SIDE_GO_PWM          = 100;
constexpr int16_t  SIDE_BACK_PWM        = 40;     // ~7 cm/s: a colour reading every ~1.2 cm
constexpr float    SIDE_HEADING_KP      = 4.0f;   // PWM per deg: the gyro keeps the line's direction
constexpr float    SIDE_HEADING_LIMIT   = 15.0f;
// No gyro for this long: give up. The IMU drops out for ~0.25 s and comes back by itself (it is set up again every IMU_RETRY_MS):
// 17 Dec, 3 searches ended at its first failed read, 1.5-3.5 s into the pick, while the arm moved. Until then the side search goes
// on without steering, and the line join, the line search and the turns on the spot stand still and wait (18 Dec: all of them).
// The 180-deg turn goes on by the encoders. (Before: 400 ms of no reading, and any failed read at once.)
constexpr uint16_t GYRO_LOST_MS         = 1500;
// Measured by AlHaitham, 17 Dec, arm fully in: colour sensor ~8 cm out, ultrasonic ~2 cm out; the sensor is 1.5 cm ahead
// of the jaw tips. A corner of a cube tilted by 30 deg is 2.2-2.5 cm nearer than the distance heard: tips 2 cm short pushed the cube along
// (17 Dec); 3.5 cm short was too far to see it well (AlHaitham, 17 Dec). So 2.5 cm: the sensor is then 1 cm short of a straight cube.
// Second look, only if nothing was seen: 1.5 cm.
constexpr float    SIDE_SENSOR_AHEAD_OF_US_CM   = 6.0f;
constexpr float    SIDE_SENSOR_AHEAD_OF_TIPS_CM = 1.5f;
constexpr float    SIDE_TIPS_SHORT_CM           = 2.5f;
constexpr float    SIDE_TIPS_SHORT_2_CM         = 1.5f;
// The grab: the cube's middle is (distance heard + half a cube) away, towards where the colour sensor found it.
constexpr float    SIDE_SENSOR_AHEAD_OF_JAWS_CM = 3.5f;   // the jaws' middle, along the arm (AlHaitham, 16 Dec)
constexpr float    SIDE_HALF_CUBE_CM            = 1.5f;
constexpr float    SIDE_GRAB_SHORT_CM           = 0.7f;   // jaws' middle this much before the cube's. 1.7 until 18 Dec (17 Dec: heard at
                                                          // 10.4 cm, closed at 727 pulses, worked); 18 Dec a pick placed right closed
                                                          // short of the cube: 1 cm deeper (AlHaitham)

// ---------- Wheels desk test (hw_wheels) ----------
// The wheels keep turning until s or space; this is only a safety net if nobody stops them.
constexpr uint16_t WHEELS_MAX_RUN_MS   = 10000;
constexpr uint16_t WHEELS_REPORT_MS    = 500;    // one W line every 0.5 s while turning

// ---------- Arm desk test (hw_arm) ----------
// Each key press turns the arm motor for one short push, then it stops by itself: the rack may
// reach its end, and a motor pushing against it heats up. Start gentle, go up with a.
constexpr uint8_t  ARM_PWM_START       = 120;    // of 255; a faster, d slower (steps of HW_PWM_STEP)
constexpr uint8_t  ARM_PUSH_CHOICES    = 4;
constexpr uint16_t ARM_PUSH_MS[ARM_PUSH_CHOICES] = {100, 200, 400, 800};   // t picks the next one
constexpr uint8_t  ARM_PUSH_DEFAULT    = 1;      // 200 ms

// ---------- Line following, first try (hw_robot key g, src/core/line_follow.h) ----------
// The robot rides one EDGE of the line: one eye on black, the other on white. Speed = the a/d speed.
// +1: drive ball first (line follower at the ball end, ahead of the wheels). -1: wheels first.
constexpr int8_t   FOLLOW_DIRECTION    = 1;      // line follower at the ball end (Munad, 4 Dec)
// Which eye rides on the black: 'R' = right eye on the line, left eye on white;
// 'L' = the opposite; 'A' = whichever edge the start sweep finds first.
// 'L' (9 Dec, tests/results/2026-12-09_line_follow.csv): the robot drifts slightly right, which
// pulls it off the line on its own side when the LEFT eye rides the line (handled well: crossed
// 1-2 %) but pushes it ACROSS the line when the right eye does (crossed 8-13 %, hard turns back).
// Put down with the right eye on the line, the start sweep carries on until the left eye has it.
// (On 4 Dec 'L' gave NO_LINE_FOUND, but the wheels hardly turned in that search: 4 and 0 pulses,
// old motors. Then 'A' = whichever eye is on the line when g is pressed.)
constexpr char     FOLLOW_EYE_ON_LINE  = 'L';
constexpr uint8_t  FOLLOW_PERIOD_MS    = 5;      // plan: read the line at 200 Hz, two-sample debounce
// Spin speed while looking for the line at the start.
constexpr uint8_t  FOLLOW_SEARCH_PWM       = 90;     // gentler sweep so it doesn't fly past the 1 cm tape
constexpr uint8_t  FOLLOW_SEARCH_FINE_PWM  = 60;     // slow creep once either eye has spotted the tape
constexpr uint8_t  FOLLOW_SEARCH_BRAKE_PWM = 90;     // active reverse-brake pulse cap when hitting the tape
constexpr uint16_t FOLLOW_SEARCH_BRAKE_MS  = 35;     // duration of the active reverse-brake pulse
constexpr uint16_t FOLLOW_SEARCH_TIMEOUT_MS = 4000;  // safety cap for the whole start search
constexpr float    FOLLOW_EYE_GAP_DEG      = 5.0f;   // measured angle between left and right eyes (4.9 deg)
// The line follower is 12 cm ahead of the axle, so 25 deg of spin moves it 12 x sin 25 = 5.1 cm
// sideways each way.
constexpr float    FOLLOW_SWEEP_DEG        = 25.0f;
// IMU in line following. false = not used (Munad, 4 Dec: test the line follower alone for now):
// the start sweep is measured in wheel pulses instead, and there is no "turned too much" stop.
constexpr bool     FOLLOW_USE_IMU      = false;
// The sweep in wheel pulses (average of both wheels), used without the IMU. 4 Dec: 32 pulses
// turned the robot about 5 deg (IMU heading), so about 6.4 pulses per degree: 25 deg = 160.
constexpr int32_t  FOLLOW_SWEEP_PULSES = 160;
// Start acquisition hold and optional bounded local search settings.
constexpr float    LINE_SEEK_DEG     = 8.0f;
constexpr int16_t  LINE_SEEK_PWM     = 75;
constexpr uint16_t LINE_SEEK_MS      = 1800;
constexpr uint16_t LINE_SEEK_HOLD_MS = 40;     // pause spin 40 ms once the target sensor hits black
// Steering presets (x key cycles them): PWM taken from one wheel and given to the other.
// soft = on the edge or just off it, hard = after crossing the line.
// 8 Dec: soft 35 (then the default) zig-zagged visibly. A simulation of this robot (see
// src/core/line_follow.h) gave soft 10 + learned bias about 3-4x less turning back and forth.
//   1 smooth (soft 10, hard 50)   2 medium (soft 20, hard 50)   3 the 4-8 Dec setting (35, 70)
constexpr uint8_t  FOLLOW_STEER_PRESETS = 3;
constexpr uint8_t  FOLLOW_SOFT_PWM[FOLLOW_STEER_PRESETS] = {10, 20, 35};
constexpr uint8_t  FOLLOW_HARD_PWM[FOLLOW_STEER_PRESETS] = {50, 50, 70};
constexpr uint8_t  FOLLOW_STEER_DEFAULT = 0;    // smooth
// Learned bias (src/core/line_follow.h): grows this many PWM per second while the robot is more
// off the edge than on it, so a steady drift is taken over and the zig-zag stays small.
constexpr float    FOLLOW_BIAS_PWM_PER_S = 10.0f;
constexpr int16_t  FOLLOW_BIAS_MAX_PWM   = 10;
// Keep the selected eye on black most of the time: white on our side increases drift memory faster
// than black reduces it.
constexpr float    FOLLOW_EDGE_BIAS_WEIGHT = 0.30f;
// Halve small left/right edge corrections after 700 ms of clean tracking without a recovery.
constexpr uint16_t FOLLOW_SETTLE_MS        = 700;
constexpr int16_t  FOLLOW_SETTLED_SOFT_PWM = 5;
// Rescue: white on our side this long (a normal wobble lasts ~100 ms) -> correction at least
// FOLLOW_RESCUE_PWM. Without it the smooth setting lost the line in 12 of 150 simulated starts
// (put down crooked AND drifting); with it, none.
constexpr uint16_t FOLLOW_RESCUE_MS      = 200;
constexpr int16_t  FOLLOW_RESCUE_PWM     = 25;
// Second stage: still white on our side after this long -> the hard correction. The simulation
// with the measured robot (8 Dec) still lost the line when it was put down crooked AWAY from the
// line on the side it drifts to (2 of 320 starts up to 10 deg, 16 up to 20 deg); with this, none,
// and just as smooth (a normal wobble never lasts 400 ms).
constexpr uint16_t FOLLOW_RESCUE2_MS     = 400;
// Run lengths (t key cycles them): following stops by itself after this.
constexpr uint8_t  FOLLOW_RUN_CHOICES  = 4;
constexpr uint16_t FOLLOW_RUN_MS[FOLLOW_RUN_CHOICES] = {3000, 5000, 10000, 20000};
constexpr uint8_t  FOLLOW_RUN_DEFAULT  = 3;      // 20 s (Munad, 4 Dec)
// Line-following speeds (m key cycles them; a / d still step by HW_PWM_STEP). PWM request; with the
// speed control on, 140 = about 24 cm/s and a scan reading every 1.2 cm. The cube scan and the
// steering were tuned at 140 (9-10 Dec); slower = more scan readings per cm of the deposit.
constexpr uint8_t  FOLLOW_SPEED_CHOICES = 4;
constexpr uint8_t  FOLLOW_SPEED_PWM[FOLLOW_SPEED_CHOICES] = {140, 120, 100, 80};
// Stops that keep the robot from wandering around the arena:
constexpr uint16_t FOLLOW_LOST_MS      = 800;    // both eyes white this long: line lost (plan: 10 cm)
constexpr uint16_t FOLLOW_BLACK_MS     = 600;    // both eyes black this long: not a 1 cm line (plan: 1.5 cm)
constexpr float    FOLLOW_MAX_TURN_DEG = 45.0f;  // the colony line is straight: more turn = not on it (IMU)
constexpr uint16_t FOLLOW_REPORT_MS    = 100;    // L line period while following

// ---------- Wheel speed control (hw_robot key k, src/core/wheel_speed.h) ----------
// Each wheel is driven to the speed its request asks for, measured by its encoder, so both wheels
// turn alike whatever the motor, the weight or the battery. Off = plain PWM, as before.
constexpr bool     SPEED_CTL_DEFAULT   = true;   // k switches it. 8 Dec runs: smoother with it on
constexpr uint8_t  SPEED_CTL_PERIOD_MS = 20;     // measure both wheels 50 times a second
// Request (PWM units) -> target speed. 8 Dec, f on the floor at PWM 140: 420 and 490 pulses/s,
// so 3.2 pulses/s per PWM on average.
constexpr float    SPEED_PPS_PER_PWM   = 3.2f;
constexpr float    SPEED_KP            = 0.1f;   // PWM per pulse/s of error, at once
constexpr float    SPEED_KP_LIMIT      = 40.0f;  // largest quick correction, PWM
constexpr float    SPEED_KI            = 1.0f;   // how fast the trim learns, per second
constexpr float    SPEED_TRIM_LIMIT    = 0.4f;   // a wheel gets at most +-40 % power
constexpr float    SPEED_FILTER        = 0.5f;   // smoothing of the measured speed (0..1)
constexpr float    SPEED_SETTLE_S      = 0.15f;  // no learning while a wheel speeds up

// ---------- Link supervision ----------
// hw_robot and the HMI (docs/hmi_protocol.md). The HMI sends a PING every 500 ms.
constexpr uint16_t HMI_LOST_MS         = 2000;  // no frame for this long: the HMI is gone
constexpr bool     HMI_LOST_STOPS      = false; // true: that stops a run the HMI started (plan O-03: not decided)
constexpr uint16_t HMI_STILL_MS        = 60;    // after a STOP: no encoder pulse for this long = the motors stand still
constexpr uint16_t HMI_END_MS          = 2000;  // a finished run shows END this long, then READY for the next one
constexpr uint16_t HEARTBEAT_PERIOD_MS = 500;   // plan: HB twice a second
constexpr uint16_t STOP_LATENCY_MAX_MS = 500;   // desk test 1: phone STOP must show up within this
constexpr uint16_t CMD_GAP_MS          = 30;    // a letter is a command only at a line start or after
                                                // this much silence (typing); module chatter is faster

// ---------- Limits the mechanical design must meet (plan, "Envelope for the mechanical design") ----------
// Checked automatically against robot_design.h by test/test_robot_design.
constexpr float MAX_WIDTH_CM                = 16.0f;  // line corridor ~20 cm; both sides face deposits on some trips
constexpr float MAX_TURN_RADIUS_CM          = 12.5f;  // = sqrt(g^2 + (gap/2)^2): 180-degree turn between two deposits
constexpr float MIN_US_AHEAD_OF_ARM_CM      = 6.0f;   // cube echo ends before the arm passes it: no reversing
constexpr float LINE_SENSOR_MAX_OFFSET_Y_CM = 0.5f;   // "on the centreline"
constexpr float CUBE_SIZE_CM                = 3.0f;   // resource cube edge

// ---------- Drive (TBD: measure on the robot) ----------
constexpr float ENC_PULSES_PER_REV = 8.0f;    // encoder pulses per motor-shaft turn
constexpr float DRIVE_GEAR_RATIO   = 46.67f;  // 185 rpm motors (check motor label)
// Distance a wheel rolls per encoder pulse.
// Measured 15 Dec 2026 (logs/device-monitor-261215-134107.log): straight drive 143.0 cm over
// ~2598 mean pulses (L 2612, R 2583) -> 0.05504 cm/pulse (~18.17 pulses/cm, eff. wheel dia ~6.54 cm).
constexpr float DRIVE_CM_PER_PULSE = 0.05504f;
constexpr float ARM_GEAR_RATIO     = 75.0f;   // 86 rpm motor (check motor label)
// Wheel pulses for a 1 degree spin on the spot (each wheel rolls (base/2) x angle). From the TBD
// numbers above: about 2.1. TBD: measure with hw_robot l/r and the IMU heading.
constexpr float SPIN_PULSES_PER_DEG =
    (WHEEL_BASE_CM / 2.0f) * (3.14159265f / 180.0f) / (3.14159265f * WHEEL_DIAMETER_CM)
    * ENC_PULSES_PER_REV * DRIVE_GEAR_RATIO;

// ---------- Gyro yaw damping and 180-degree line turn (line_gyro.h, line_turn.h, hw_robot G) ----------
constexpr float    LINE_RATE_FILTER     = 0.45f;
constexpr float    LINE_RATE_GAIN       = 0.8f;    // PWM per deg/s while cruising on the black edge
constexpr int16_t  LINE_RATE_LIMIT      = 4;       // max gyro damping adjustment per wheel
constexpr uint16_t LINE_GYRO_GAP_MS     = 60;      // max age of a valid IMU sample
constexpr float    LINE_TURN_SLOW_DEG   = 135.0f;  // slow down spin past this gyro angle
// Which way to turn (AlHaitham, 15 Dec): the ball side always swings over the pick-up side. Gripper facing the
// pick-up areas: LEFT; gripper facing our colony: RIGHT. (false = the other way round.)
constexpr bool     LINE_TURN_OVER_PICKUP = true;
// Earliest angle at which the stripe is accepted. The robot's middle rides ~0.8 cm beside the stripe, so a
// right turn should meet it at ~170 deg (a left one at ~190). Before that the eyes may cross our zones'
// borders, at ~55-125 deg.
constexpr float    LINE_TURN_MIN_DEG    = 150.0f;
constexpr float    LINE_TURN_MAX_DEG    = 205.0f;  // stop if stripe not found by this gyro angle
constexpr uint16_t LINE_TURN_SETTLE_MS  = 250;     // brake before spin, and verify stripe after stopping
constexpr uint16_t LINE_TURN_TIMEOUT_MS = 3500;
// Rolled past the stripe after the cut (3-4 deg, 3 of 9 turns on 15 Dec)? No turning back on the spot any more (17 Dec:
// it rolled past the other way too and wobbled): line following starts at once and steers back while driving.
constexpr int32_t  LINE_TURN_SLOW       = static_cast<int32_t>(130 * SPIN_PULSES_PER_DEG);
constexpr int32_t  LINE_TURN_MIN        = static_cast<int32_t>(150 * SPIN_PULSES_PER_DEG);
constexpr int32_t  LINE_TURN_LIMIT      = static_cast<int32_t>(215 * SPIN_PULSES_PER_DEG);

// ---------- Start move: drive to the line, quarter circle to the right onto it (line_join.h, hw_robot D) ----------
// Put down facing the line, the line sensors ~15.5 cm before it (13-18 is fine). The zones' borders are
// ~10 cm before the line, so black counts only after JOIN_MIN_CM.
constexpr int16_t  JOIN_PWM          = 110;      // middle of the robot; ~19 cm/s
constexpr float    JOIN_MIN_CM       = 10.0f;
constexpr float    JOIN_MAX_CM       = 24.0f;    // no line by then: stop
constexpr float    JOIN_RADIUS_CM    = 12.8f;    // sensors 12 cm ahead of the axle + ~0.8: the axle rides beside the stripe
constexpr float    JOIN_EDGE_DEG     = 75.0f;    // from this turn on, the left eye on black = our stripe
constexpr float    JOIN_EDGE_IN_DEG  = 1.5f;     // then point this much farther: the stripe is ~4 deg wide
constexpr float    JOIN_ROLL_S       = 0.1f;     // it rolls on by turn rate x this once the turn stops
constexpr uint8_t  JOIN_RATE_MS      = 20;       // turn rate measured over this
constexpr float    JOIN_STILL_DPS    = 15.0f;    // turning slower than this = settled
constexpr float    JOIN_LOOK_DEG     = 12.0f;    // stripe not seen after the turn: turn on slowly, to 90 + this at most
constexpr uint16_t JOIN_LOOK_MAX_MS  = 1500;
constexpr uint16_t JOIN_SETTLE_MIN_MS = 150;     // stands still this long after turning...
constexpr uint16_t JOIN_SETTLE_MAX_MS = 600;     // ...or this long if the gyro never reads still
constexpr float    JOIN_KP           = 3.0f;     // PWM per deg off the wanted heading
constexpr float    JOIN_KP_LIMIT     = 30.0f;
constexpr uint16_t JOIN_STUCK_MS     = 800;      // not 1 cm by then: not moving
constexpr uint16_t JOIN_ARC_MAX_MS   = 3500;
constexpr float    JOIN_BACK_CM      = 10.0f;    // D: backs up this far from where the turn ended (wheel encoders)
constexpr int16_t  JOIN_BACK_PWM     = 90;       // ~16 cm/s
constexpr float    JOIN_BACK_SLOW_PWM = 50.0f;   // starts and ends at this
constexpr float    JOIN_BACK_PWM_PER_MS = 0.2f;  // speeds up: 50 -> 90 in 0.2 s
constexpr float    JOIN_BACK_PWM_PER_CM = 20.0f; // slows down over the last 2 cm
constexpr float    JOIN_BACK_STOP_CM = 0.2f;     // stops the wheels this much before the end
constexpr float    JOIN_AXLE_CM      = 12.1f;    // T: from the line seen to the axle on it (15 Dec: 11.3 was ~0.8 short)
constexpr float    JOIN_ROLL_CM      = 0.4f;     // T: rolls on this far once the wheels stop (measured 15 Dec)
constexpr uint16_t JOIN_STAND_MS     = 250;      // stands still this long before going the other way

// ---------- Timing ----------
constexpr uint16_t CONTROL_PERIOD_MS = 10;    // main control loop, 100 Hz

// ---------- Track, team frame (cm) ----------
constexpr float TRACK_W_CM    = 130.0f;
constexpr float TRACK_H_CM    = 110.0f;
constexpr float COLONY_LINE_Y = 35.0f;

constexpr float DEPOSIT_X_MIN[3] = {20.0f, 55.0f, 90.0f};
constexpr float DEPOSIT_X_MAX[3] = {40.0f, 75.0f, 110.0f};
constexpr float DEPOSIT_Y_MIN    = 45.0f;
constexpr float DEPOSIT_Y_MAX    = 65.0f;

constexpr float ZONE_X[5]   = {20.0f, 42.5f, 65.0f, 87.5f, 110.0f};  // OBS HAB FARM IND REC
constexpr float ZONE_Y_MIN  = 10.0f;
constexpr float ZONE_Y_MAX  = 25.0f;

constexpr float TURN_SPOT_X[2]  = {47.5f, 82.5f};

// ---------- Autonomous test (AUTOTEST) measurements (Munad, 15 Dec 2026) ----------
// Habitat drop: arm pulses from fully retracted that put a held cube inside the Habitat zone
// (robot on the colony line, heading back towards x = 0, arm side facing the zones).
// 746 until 16 Dec. 936 (3.4 cm more, calculated after the arm was mounted farther in) dropped the cube too far
// out on the robot: 750 (AlHaitham, 16 Dec).
constexpr int16_t PLACE_ARM_PULSES            = 750;
constexpr float   PLACE_OPEN_CM               = 3.0f;  // the jaws open while the arm comes in this far, then close at once (AlHaitham, 17 Dec)
constexpr uint16_t PLACE_SETTLE_MS            = 300;   // arm stopped this long before the jaws open
// Start pose: robot facing the colony line, centred between the Observation (x = 20) and
// Habitat (x = 42.5) zone centres, with the line ~15-16 cm ahead of the robot.
// PROVISIONAL (AlHaitham, 15 Dec): we are free to choose the start; the plan said x = 47.5, now 31.25,
// and it may still change. On the mat there is only the blue cube during the autotest.
constexpr float   AUTOTEST_START_X_CM         = 31.25f;
constexpr float   AUTOTEST_START_LINE_GAP_CM  = 15.5f;
constexpr float   LINE_EYES_AHEAD_OF_AXLE_CM  = 12.0f;   // measured 8 Dec (Munad)
// The whole auto-test (src/core/autotest.h, hw_robot A). x = the middle of the axle.
constexpr float   GRIP_AHEAD_OF_AXLE_CM       = 8.25f;   // jaws' middle, measured 8-8.5 (AlHaitham, 15 Dec)
constexpr float   US_AHEAD_OF_AXLE_CM         = GRIP_AHEAD_OF_AXLE_CM + GRIP_BEHIND_US_CM;
constexpr float   AUTOTEST_PLACE_X_CM         = ZONE_X[1] + GRIP_AHEAD_OF_AXLE_CM;   // heading -x: jaws at Habitat's middle
// Close cube (src/core/close_cube.h, AlHaitham 17 Dec): heard nearer than CLOSE_CUBE_CM, the cube is level with the gripper and the side
// search's drive past it pushes it sideways. Then the robot backs up, turns right on the spot until the arm points at it, and runs
// the side search along that heading; after the pick it drives back and turns back to the line.
// Before the turn the arm goes out to CLOSE_BASE_PULSES and the colour sensor measures the background there, far from the cube:
// measured on the way (as for other cubes) the sensor was right in front of the cube, and a blue cube was read as yellow (17 Dec).
constexpr float   CLOSE_CUBE_CM               = 8.0f;
constexpr float   US_LEFT_OF_AXLE_CM          = 7.0f;    // the ultrasonic's face, left of the axle's middle (AlHaitham, 18 Dec; 9 was derived)
constexpr long    CLOSE_BASE_PULSES           = 130;     // the background place: past PICK_LOOK_FROM_PULSES (the robot's own parts)
constexpr float   CLOSE_BASE_CLEAR_CM         = 4.5f;    // ...with the colour sensor this far from the cube's middle along the line
constexpr uint16_t CLOSE_BASE_MAX_MS          = 2500;
constexpr float   JAWS_HALF_OPEN_CM           = 3.25f;   // open jaws ~6.5 cm apart (17 Dec)
constexpr float   CLOSE_CLEAR_CM              = 1.0f;    // nothing on the gripper nearer than this to the cube in the turn, at any tilt
constexpr float   CLOSE_MAX_BACK_CM           = 10.0f;
constexpr float   CLOSE_MAX_TURN_DEG          = 45.0f;
constexpr float   AUTOTEST_MAX_X_CM           = 104.0f;  // no cube by then: stop (the front is at 123 of 130)
constexpr float   AUTOTEST_X_MARGIN_CM        = 4.0f;    // a cube seen this far outside a pick-up area still counts
constexpr float   AUTOTEST_ZONE_STOP_CM       = 1.0f;    // stops following this much before the place
constexpr uint8_t AUTOTEST_PWM                = 120;     // following speed (140 = keys): an ultrasonic reading every 1.1 cm, not 1.3
constexpr uint8_t AUTOTEST_PICK_TRIES         = 2;       // picks without a cube before giving up
constexpr long    AUTOTEST_ARM_IN_PULSES      = 150;     // arm farther out than this: never drive on with it
constexpr uint32_t AUTOTEST_LIMIT_MS          = 120000;  // rule: under 2 minutes (reported, it does not stop)
constexpr uint16_t IMU_RETRY_MS               = 250;     // the IMU stopped answering: try again this often
constexpr float FENCE_MARGIN_CM = 3.0f;       // allowed x range: [R + 3, 130 - R - 3]

}  // namespace cfg
