// Robot test (assembled robot, 30 Nov 2026): motors, encoders, ultrasonic, line follower and IMU,
// the first line following (4 Dec 2026), and picking a cube with the arm, gripper and colour sensor
// (10 Dec 2026).
//
//   Upload:  pio run -e hw_robot -t upload      (battery pack ON: USB alone cannot turn the motors)
//   Monitor: pio device monitor -e hw_robot
//
// SAFETY: every motor command stops by itself (wheels after cfg::HW_RUN_MS, the arm after
// cfg::HW_NUDGE_MS, the gripper after cfg::HW_GRIP_MS). s or the space bar stops everything at once.
// Works from the phone too.
//
// Single motors, raw direction (to find out which way is which; the sign settings are NOT used):
//   1 / q   cfg::DRIVE_LEFT_SLOT  (the left wheel, if config.h is right)   +PWM / -PWM
//   2 / w   cfg::DRIVE_RIGHT_SLOT (the right wheel, if config.h is right)  +PWM / -PWM
//   3 / e   cfg::ARM_SLOT (arm, rack): 3 = OUT, e = IN (cfg::ARM_OUT_SIGN)  (short nudge). OUT moves
//           are cut at cfg::ARM_OUT_MAX_PULSES (the OUT end has no stop). e is NOT cut (Munad, 10 Dec):
//           it moves in from anywhere, so stop pressing it once the arm is in (the inner end is a hard
//           stop: pushing into it damages the rack). Wherever the arm goes farther in than 0 becomes 0
//   9       "the arm is fully IN now" = 0. Nothing moves. The arm is also taken as fully in at start-up
//   4 / 5   gripper jaws CLOSE / OPEN (cfg::GRIP_CLOSE_SIGN): 2-wire DC motor on DC output 4B (short push)
//   7 / 8   gripper CLOSE / OPEN fully: by the COUNT of how far they are closed (no sensor), never
//           past fully open (cfg::GRIP_TRAVEL_MS = open -> closed; taken as fully open at start-up)
//   6       gripper keys: try the NEXT DC output (4A 4B 3A 2A 1A), with one short + push on it
//   (arm and gripper: their own PWM, cfg::HW_ARM_PWM / HW_GRIP_PWM, not the a / d / m speed)
// Whole robot (uses cfg::DRIVE_LEFT_SIGN / DRIVE_RIGHT_SIGN):
//   f forward   b backward   l spin left   r spin right
// Other: a faster  d slower  z wheel encoders to 0  p status  v version  h help
// Sensors: u ultrasonic live  n line follower live  i IMU live  c IMU calibrate (also by itself at start)
// Line following (src/core/line_follow.h): g go = search the line, then follow its edge
//   t run time 3/5/10/20 s   x steering 1 smooth / 2 medium / 3 strong
//   m speed: cycles cfg::FOLLOW_SPEED_PWM (140 -> 120 -> 100 -> 80 -> 140); a / d step by 20
// Wheel speed control (src/core/wheel_speed.h): k on/off. On: f b l r and line following drive each
//   wheel to the asked speed with its encoder; the learned trims are printed when a move ends.
// Cube scan (src/core/scan.h): o on/off. While line following, the side ultrasonic reads every
//   cfg::SCAN_PERIOD_MS; the width an object shows while the robot drives past, and its distance,
//   tell a cube from the other robot. A CUBE stops the robot; anything else is reported and
//   following goes on (FAR = too far for the arm, never a cube).
// Gripper line-up (src/core/align.h): j on/off. After a CUBE the robot drives (encoders, plain PWM)
//   until the middle of the jaws, cfg::GRIP_BEHIND_US_CM behind the ultrasonic, is level with the
//   cube's middle: it waits until it has stopped rolling, then moves slowly back or forward, cutting
//   the power a little early (the roll-on, learned), until it is within cfg::ALIGN_TOLERANCE_CM.
//   Then (y on/off) it STRAIGHTENS: turns on the spot back to the line's direction (its mean heading,
//   wheel encoders, over the last 1.5 s of following), and CHECKS the line-up again. Each cube stop
//   is numbered (#1, #2...) so a ruler result can be given for each.
// Pick (src/core/pick.h, src/core/color_id.h): P on/off = after each cube line-up; 0 = pick NOW from
//   where the robot stands. Arm IN to its inner end + jaws OPEN, arm OUT slowly until the colour sensor
//   sees a cube colour (it stops and looks again, still), 6.5 cm more out (the sensor is that far ahead of
//   the jaws' middle; X cycles 4.5/5.5/6.5/7.5 cm), jaws CLOSE, arm IN, then line following again
//   (after a cube stop). While it holds a cube, line following goes past other cubes.
//   C = colour sensor live on/off.
// Place (src/core/place.h): H = place the held cube NOW, from where the robot stands: arm OUT to
//   cfg::PLACE_ARM_PULSES, jaws OPEN, arm IN, jaws CLOSE. If the arm gets stuck going out it comes back with the cube.
//
// While a motor runs, 10 lines a second:
//   E,<t ms>,<pwm1>,<pwm2>,<pwm3>,<enc1>,<enc2>,<enc3>,<speed1>,<speed2>,<speed3>
//     enc = encoder pulses since the last z, speed = pulses per second
// When it stops:
//   T,<ran ms>,<pulses 1>,<pulses 2>,<pulses 3>     pulses gained during this run
//   # turned <deg> deg (IMU)                         heading change during the run, + = left
//
// While line following, on every change and 10 times a second:
//   L,<t ms>,<SEARCH or place>,<left eye>,<right eye>,<pwm left>,<pwm right>,<heading>
//     place = EDGE (wanted eye black), WHITE, BOTH_BLACK, CROSSED (other eye black),
//     WHITE_AFTER_CROSS; eyes B = black, W = white
// When it ends:
//   R,<result>,<edge>,<follow ms>,<ms white>,<ms edge>,<ms both black>,<ms crossed>,<ms white after cross>,
//     <pulses left>,<pulses right>,<turned deg since g>
// Ultrasonic live: U,<t ms>,<cm>   (0 = no echo within cfg::US_MAX_CM)
// While line following with the cube scan on:
//   U,<t ms>,<cm>,<x cm travelled since following began>,<heading deg from the wheel encoders, + = left>
//   and when an object has passed:
//   O,<t ms>,<NOISE/CUBE/OBSTACLE/ROBOT/FAR>,<width seen cm>,<core width cm>,<distance cm>,
//     <x first cm>,<x last cm>,<readings>,<1 = faint start>
//   core width = without the readings more than cfg::SCAN_CORE_BAND_CM beyond the distance
// While lining the gripper up, on every change and 10 times a second:
//   A,<t ms>,<SETTLE/MOVE/DONE/FAILED>,<x cm>,<target x cm>,<to go cm, + = forward>,<PWM request>
// While straightening:
//   S,<t ms>,<SETTLE/MOVE/DONE/FAILED>,<heading deg>,<line's direction deg>,<to go deg, + = left>,<PWM request>
// WHOLE AUTO-TEST (src/core/autotest.h): A = start move T, seek the cube, line up, pick, 180-deg turn, back to
//   Habitat, place. "# AUTO <s>: <step>, axle at x = <cm>" at every step. s or space stops it; other keys wait.
// Start move (src/core/line_join.h): D = from ~15 cm before the line, facing it: straight until a line
//   sensor sees it, quarter circle to the right, back up 10 cm, then line following (as g).
//   T = the same start, but straight on until the axle is on the line, then 90 deg right on the spot.
// 180-deg turn: G turns LEFT when the gripper faces the pick-up areas, RIGHT when it faces our colony.
//   The program keeps track from turn to turn; F corrects it.
//
// While picking (or placing: D, with OUT/SETTLE/OPEN/RETRACT), on every change and 5 times a second:
//   P,<t ms>,<PREP/REACH/CONFIRM/EXTRA/CLOSE/RETRACT>,<arm pulses from its inner end>,<arm PWM, + = out>,<jaws PWM, + = close>
// Colour readings (while reaching, or C live):
//   C,<t ms>,<R>,<G>,<B>,<clear>,<r = R/clear>,<g>,<b>,<NONE/YELLOW/BLUE/RED/BACKGROUND/UNSURE/SATURATED>,
//     <best fitting colour>,<its fit error>,<the next colour's>,<cube clear light>,<background share>,
//     <arm pulses>,<clear LEDs on>,<clear LEDs off>
//   R, G, B, clear = LEDs on minus LEDs off (gain x16): only our own LED light back. The first readings
//   (BACKGROUND) are what comes back with nothing in front; every later reading is fitted as part of
//   that background + a cube colour (src/core/color_id.h classifyMix). UNSURE = read by time, not VALID
//
// Line follower (n live on/off): N,<t ms>,<S1>,<S2>   0 = black, 1 = white. A line is printed at once
//   whenever a sensor changes, and every 0.5 s anyway.
// IMU (i live on/off, c = calibrate: keep it still 2 s, then heading = 0):
//   G,<t ms>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<heading>   acceleration in g, turn rates in deg/s,
//   heading = gz minus its bias, added up over time (deg, + = turning left seen from above)

#include <Arduino.h>
#include <Wire.h>
#include <MeMegaPi.h>
#include "config.h"
#include "core/align.h"
#include "core/color_id.h"
#include "core/line_follow.h"
#include "core/line_gyro.h"
#include "core/line_join.h"
#include "core/line_turn.h"
#include "core/pick.h"
#include "core/side_search.h"
#include "core/close_cube.h"
#include "core/place.h"
#include "core/autotest.h"
#include "core/frame_text.h"
#include "core/mission.h"
#include "core/scan.h"
#include "core/wheel_speed.h"
#include "desk_io.h"

namespace {

Print& out = desk::out();

constexpr uint8_t N = 3;   // encoder motors: left wheel, right wheel, arm (slot 3). Gripper: see below
// The library's motor objects can't be copied, so three objects and a table of pointers.
MeEncoderOnBoard motorLeft(cfg::DRIVE_LEFT_SLOT);
MeEncoderOnBoard motorRight(cfg::DRIVE_RIGHT_SLOT);
MeEncoderOnBoard motorArm(cfg::ARM_SLOT);
MeEncoderOnBoard* const motor[N] = {&motorLeft, &motorRight, &motorArm};

// Encoder interrupts: channel A rising, channel B gives the direction (Makeblock's own example).
template <uint8_t I>
void onEncoder() {
    if (digitalRead(motor[I]->getPortB()) == 0) motor[I]->pulsePosMinus();
    else                                        motor[I]->pulsePosPlus();
}

long readPulses(uint8_t i) {
    noInterrupts();                      // a long is 4 bytes: don't read it half-updated
    const long p = motor[i]->getPulsePos();
    interrupts();
    return p;
}

// The arm's encoder at its inner end (0). No homing: driving the arm into that end damages the rack.
// 0 = where the arm is at start-up or at key 9 ("the arm is in now"), and moves along whenever the
// arm goes farther in (e, loop()). The pick stops cfg::ARM_IN_STOP_PULSES + margin before it.
long armZero = 0;
long armPos() { return (readPulses(2) - armZero) * cfg::ARM_OUT_SIGN; }   // pulses from the inner end, + = out

// ---------- Line follower ----------
bool     lineLive    = false;
uint8_t  lastLine    = 0xFF;
uint32_t lastLineMs  = 0;

uint8_t readLine() {
    return (digitalRead(cfg::LINE_PIN_S1) << 1) | digitalRead(cfg::LINE_PIN_S2);
}

// The same two sensors as the robot's left and right eye (0 on the pin = black).
linefollow::Eyes readEyes() {
    const bool s1Black = digitalRead(cfg::LINE_PIN_S1) == LOW;
    const bool s2Black = digitalRead(cfg::LINE_PIN_S2) == LOW;
    return cfg::LINE_S1_IS_LEFT ? linefollow::Eyes{s1Black, s2Black} : linefollow::Eyes{s2Black, s1Black};
}

// ---------- Line following (g / G) ----------
linefollow::Follower follower;
linefollow::LineTurn lineTurn;
linefollow::LineJoin joiner;
autotest::AutoTest autoTest;                           // the whole auto-test (A)
bool     turnRequested     = false;
bool     facingPickup      = true;                     // the gripper faces the pick-up areas (false: our colony)
void cancelTurn() {                                    // the 180-deg turn, and the start move
    turnRequested = false;
    lineTurn.cancel();
    joiner.cancel();
}
uint32_t lastEdgeMs        = 0;
uint32_t lastTurnPrintMs   = 0;                        // T lines: on every change of the eyes or state
linefollow::Eyes            lastTurnEyes{false, false};
linefollow::LineTurn::State lastTurnState = linefollow::LineTurn::State::Idle;
uint8_t  steerIdx          = cfg::FOLLOW_STEER_DEFAULT;
uint8_t  runIdx            = cfg::FOLLOW_RUN_DEFAULT;
uint32_t lastFollowMs      = 0;
uint32_t lastFollowPrintMs = 0;
linefollow::Phase lastPhase = linefollow::Phase::Idle;
linefollow::Place lastPlace = linefollow::Place::OffNear;
long     followEnc0[2]     = {0, 0};
float    followHeading0    = 0.0f;

// ---------- IMU (MPU-6050) ----------
constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;
constexpr uint8_t MPU_CONFIG       = 0x1A;
constexpr uint8_t MPU_GYRO_CONFIG  = 0x1B;
constexpr uint8_t MPU_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;   // 14 bytes: ax ay az temp gx gy gz, big-endian
constexpr uint8_t MPU_WHO_AM_I     = 0x75;

bool     imuOk       = false;
bool     imuLive     = false;
uint32_t lastImuMs   = 0;
uint32_t lastImuPrintMs = 0;
int16_t  imuRaw[7];
float    gyroBiasZ   = 0.0f;   // deg/s
float    headingDeg  = 0.0f;
float    yawRateDegS = 0.0f;   // latest bias-corrected Z gyro rate (+ = turning left)
uint16_t biasLeft    = 0;      // > 0 while calibrating
float    biasSum     = 0.0f;
linefollow::YawDamper damper;
bool     calibrated  = false;
bool     imuDropped  = false;   // stopped answering after a good calibration: loop() tries to get it back
uint32_t lastImuTryMs = 0;
bool     gyroRun     = false;
float    zSign       = 1.0f;   // +1 chip-up, -1 upside-down: keeps +rate = turning left
float    minRate     = 0.0f;
float    maxRate     = 0.0f;
bool     level       = false;

bool gyroFresh(uint32_t now) {
    return imuOk && calibrated && now - lastImuMs <= cfg::LINE_GYRO_GAP_MS;
}

// Fresh, or dropped out less than GYRO_LOST_MS ago after a good calibration: it is set up again by itself, so wait for it (18 Dec).
bool gyroSoon(uint32_t now) {
    return gyroFresh(now) || (imuDropped && now - lastImuMs <= cfg::GYRO_LOST_MS);
}

// I2C: the IMU and the colour sensor share the bus (ports 6, 7 and 8), each at its own address.
bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t v) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(v);
    return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

bool mpuWrite(uint8_t reg, uint8_t v) { return i2cWrite(cfg::IMU_I2C_ADDR, reg, v); }
bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) { return i2cRead(cfg::IMU_I2C_ADDR, reg, buf, n); }

bool imuSetup() {
    return mpuWrite(MPU_PWR_MGMT_1, 0x01)            // awake, clock from the X gyro
        && mpuWrite(MPU_CONFIG, cfg::IMU_DLPF_CFG)   // low-pass 44 Hz
        && mpuWrite(MPU_GYRO_CONFIG, 0x08)           // +-500 deg/s
        && mpuWrite(MPU_ACCEL_CONFIG, 0x00);         // +-2 g
}

bool imuInit() {
    uint8_t who = 0;
    if (!mpuRead(MPU_WHO_AM_I, &who, 1)) {
        out.print(F("# IMU: no answer at I2C 0x68 (check the cable, port "));
        out.print(cfg::IMU_PORT);
        out.println(F("; only ports 6, 7 and 8 have I2C)"));
        return false;
    }
    out.print(F("# IMU: WHO_AM_I 0x"));
    out.print(who, HEX);
    out.println(who == 0x68 ? F(" (MPU-6050, as expected)") : F(" (unexpected!)"));
    if (who != 0x68) return false;
    return imuSetup();
}

bool imuSample() {
    uint8_t b[14];
    if (!mpuRead(MPU_ACCEL_XOUT_H, b, sizeof(b))) return false;
    for (uint8_t i = 0; i < 7; ++i) imuRaw[i] = static_cast<int16_t>((b[2 * i] << 8) | b[2 * i + 1]);
    return true;
}

float acc(uint8_t i)  { return imuRaw[i] / cfg::IMU_ACC_LSB_PER_G; }        // i = 0, 1, 2
float gyro(uint8_t i) { return imuRaw[4 + i] / cfg::IMU_GYRO_LSB_PER_DPS; }  // i = 0, 1, 2

int16_t  pwm[N]      = {0, 0, 0};
uint8_t  speedPwm    = cfg::HW_PWM_START;
bool     running     = false;
float    runHeading0 = 0.0f;
uint32_t runStartMs  = 0;
uint32_t runLimitMs  = 0;
long     runStart[N] = {0, 0, 0};
long     lastPos[N]  = {0, 0, 0};
uint32_t lastReportMs = 0;
bool     usLive      = false;
uint32_t lastUsMs    = 0;

void applyPwm() {
    for (uint8_t i = 0; i < N; ++i) motor[i]->setMotorPwm(pwm[i]);
}

// ---------- Wheel speed control (k on/off, src/core/wheel_speed.h) ----------
// Whole-robot moves (f b l r) and line following ask for each wheel in robot terms: + = forward,
// PWM units. With the control off that goes to the motor as it is (through the wheel signs); with
// it on, each wheel's controller turns it into the PWM that gives the asked speed.
wheelspeed::Wheel wheelCtl[2];                  // 0 = left wheel, 1 = right wheel
const int8_t wheelSign[2] = {cfg::DRIVE_LEFT_SIGN, cfg::DRIVE_RIGHT_SIGN};
bool     speedCtl   = cfg::SPEED_CTL_DEFAULT;   // k switches it
bool     ctlActive  = false;                    // the wheels go through wheelCtl right now
int16_t  request[2] = {0, 0};
uint32_t lastCtlMs  = 0;

long fwdPulses(uint8_t i) { return readPulses(i) * wheelSign[i]; }   // + = forward

void initSpeedCtl() {
    wheelspeed::Params p;
    p.ppsPerPwm = cfg::SPEED_PPS_PER_PWM;
    p.refPps    = cfg::SPEED_PPS_PER_PWM * cfg::HW_PWM_START;
    p.kp        = cfg::SPEED_KP;
    p.kpLimit   = cfg::SPEED_KP_LIMIT;
    p.ki        = cfg::SPEED_KI;
    p.trimLimit = cfg::SPEED_TRIM_LIMIT;
    p.filter    = cfg::SPEED_FILTER;
    p.settleS   = cfg::SPEED_SETTLE_S;
    for (uint8_t i = 0; i < 2; ++i) wheelCtl[i].setParams(p);
}

void driveWheels(int16_t left, int16_t right, uint32_t now) {
    request[0] = left;
    request[1] = right;
    if (speedCtl && !ctlActive) {
        for (uint8_t i = 0; i < 2; ++i) wheelCtl[i].start(fwdPulses(i), now);
        ctlActive = true;
        lastCtlMs = now;
    }
    for (uint8_t i = 0; i < 2; ++i) {
        const int16_t fwd = ctlActive ? wheelCtl[i].output(request[i], now) : request[i];
        pwm[i] = fwd * wheelSign[i];
    }
    applyPwm();
}

void updateSpeedCtl(uint32_t now) {
    if (!ctlActive || now - lastCtlMs < cfg::SPEED_CTL_PERIOD_MS) return;
    lastCtlMs = now;
    for (uint8_t i = 0; i < 2; ++i) {
        wheelCtl[i].measure(fwdPulses(i), now);
        pwm[i] = wheelCtl[i].output(request[i], now) * wheelSign[i];
    }
    applyPwm();
}

void stopSpeedCtl() {
    ctlActive  = false;
    request[0] = request[1] = 0;
}

void printTrims() {
    out.print(F("# wheel speed control "));
    out.print(speedCtl ? F("ON") : F("OFF"));
    out.print(F(", learned trim left "));
    out.print(wheelCtl[0].trim() * 100.0f, 0);
    out.print(F(" %, right "));
    out.print(wheelCtl[1].trim() * 100.0f, 0);
    out.print(F(" % (+ = needs more power than asked)"));
}

// ---------- Line following: names and reports (names in flash, F(), to save SRAM) ----------
const __FlashStringHelper* placeName(linefollow::Place p) {
    switch (p) {
        case linefollow::Place::OffNear: return F("WHITE");
        case linefollow::Place::OnEdge:  return F("EDGE");
        case linefollow::Place::OnLine:  return F("BOTH_BLACK");
        case linefollow::Place::Crossed: return F("CROSSED");
        case linefollow::Place::OffFar:  return F("WHITE_AFTER_CROSS");
    }
    return F("?");
}

const __FlashStringHelper* resultName(linefollow::Result r) {
    switch (r) {
        case linefollow::Result::TimeUp:        return F("TIME_UP");
        case linefollow::Result::NoLine:        return F("NO_LINE_FOUND");
        case linefollow::Result::Lost:          return F("LINE_LOST");
        case linefollow::Result::OnBlack:       return F("BLACK_TOO_LONG");
        case linefollow::Result::TurnedTooMuch: return F("TURNED_TOO_MUCH");
        case linefollow::Result::Stopped:       return F("STOPPED");
        case linefollow::Result::None:          break;
    }
    return F("-");
}

const __FlashStringHelper* resultWhy(linefollow::Result r) {
    switch (r) {
        case linefollow::Result::TimeUp:        return F("followed for the whole run time");
        case linefollow::Result::NoLine:        return F("the sweep found no line: put one eye over the line and try again");
        case linefollow::Result::Lost:          return F("both eyes on white too long: the robot left the line");
        case linefollow::Result::OnBlack:       return F("both eyes on black too long: a crossing line, the boundary or a black area");
        case linefollow::Result::TurnedTooMuch: return F("the heading turned too much: it was not riding a straight line");
        case linefollow::Result::Stopped:       return F("stopped by a key");
        case linefollow::Result::None:          break;
    }
    return F("-");
}

void printFollowLine(uint32_t now, const linefollow::Wheels& w) {
    const linefollow::Eyes e = follower.eyes();
    out.print(F("L,"));
    out.print(now);
    out.print(',');
    if (follower.phase() == linefollow::Phase::Search) out.print(F("SEARCH"));
    else                                               out.print(placeName(follower.place()));
    out.print(',');
    out.print(e.leftBlack ? 'B' : 'W');
    out.print(',');
    out.print(e.rightBlack ? 'B' : 'W');
    out.print(',');
    out.print(w.left);
    out.print(',');
    out.print(w.right);
    out.print(',');
    out.println(headingDeg, 1);
}

void printPercent(const __FlashStringHelper* label, linefollow::Place p, uint32_t total) {
    out.print(label);
    out.print(follower.msIn(p) * 100UL / total);
    out.print(F(" %"));
}

void printFollowResult(const __FlashStringHelper* why = nullptr) {
    const uint32_t ms = follower.followMs();
    out.print(F("R,"));
    out.print(resultName(follower.result()));
    out.print(',');
    switch (follower.edge()) {
        case linefollow::Edge::LineUnderLeftEye:  out.print(F("LEFT_EYE_ON_LINE"));  break;
        case linefollow::Edge::LineUnderRightEye: out.print(F("RIGHT_EYE_ON_LINE")); break;
        case linefollow::Edge::None:              out.print(F("NONE"));              break;
    }
    out.print(',');
    out.print(ms);
    for (uint8_t i = 0; i < linefollow::PLACES; ++i) {
        out.print(',');
        out.print(follower.msIn(static_cast<linefollow::Place>(i)));
    }
    out.print(',');
    out.print(readPulses(0) - followEnc0[0]);
    out.print(',');
    out.print(readPulses(1) - followEnc0[1]);
    out.print(',');
    out.println(headingDeg - followHeading0, 1);

    out.print(F("# line following ended: "));
    out.println(why ? why : resultWhy(follower.result()));
    if (ms > 0) {
        out.print(F("# followed "));
        out.print(ms / 1000.0f, 1);
        out.print(F(" s:"));
        printPercent(F(" edge "), linefollow::Place::OnEdge, ms);
        printPercent(F(", white "), linefollow::Place::OffNear, ms);
        printPercent(F(", both black "), linefollow::Place::OnLine, ms);
        printPercent(F(", crossed "), linefollow::Place::Crossed, ms);
        printPercent(F(", white after crossing "), linefollow::Place::OffFar, ms);
        out.println();
        out.print(F("# learned bias at the end: "));
        out.print(follower.bias(), 1);
        out.println(F(" PWM towards the eye on the line"));
    }
}

void endScan();
void sendScanObject(const scan::Object& o);
void sendScanEnd();
void sendPick(const __FlashStringHelper* what, colorid::Colour c);
void sendEvent(const __FlashStringHelper* name, const __FlashStringHelper* value);
void sendSide(float offCm);
void endStep(uint32_t now, const __FlashStringHelper* why);
bool startPick(uint32_t now, bool follow, bool atCube = false);
void cancelPick(const __FlashStringHelper* why);
pick::Picker picker;
place::Placer placer;
bool armHoming = false;             // the HMI brings the arm in, by the encoder (updateArmHome)
sidesearch::SideSearch side;        // after a cube stop: looks for the cube with the colour sensor, along the line
bool sideBroke = false;             // the last search was cut short: the auto-test stops, it must not just drive on
float sideDir = 0.0f;               // the heading the side search keeps (the line's, or the close cube's turned one)
colorid::Colour sideColour = colorid::Colour::None;   // the strongest reading of the side search
long grabAt     = 0;                // after a side search that found the cube: the arm position to grip at, 0 = look for it
bool pickArmOut = false;            // the next pick goes on from where the side search left the arm, jaws open
// A close cube (cfg::CLOSE_CUBE_CM): where the robot is in the sequence.
//   Retreat  along the line to where it can turn safely; meanwhile the arm goes out a little (cfg::CLOSE_BASE_PULSES)
//   Base     stands there until the colour sensor has measured the background, far from the cube
//   Aim      turns right on the spot   Picking  side search and pick   Undo, Unaim  back onto the line
enum class Close : uint8_t { Idle, Retreat, Base, Aim, Picking, Undo, Unaim };
Close    closePhase   = Close::Idle;
float    closeTurnDeg = 0.0f;    // + = right of the line
float    closeDist    = 0.0f;    // after the turn: the cube's face from the ultrasonic's face, along the arm
float    closeAimX    = 0.0f;    // alignX() where it turned: it drives back there after the pick
bool     closeFollow  = false;   // follow the line on once back on it (not in the auto-test)
bool     closeBaseKept = false;  // the background is measured: the side search keeps it
uint32_t closeBaseMs  = 0;
bool  closeOn() { return closePhase != Close::Idle; }
void  closeEnd() { closePhase = Close::Idle; closeBaseKept = false; }
bool  closeArm() { return closePhase == Close::Retreat || closePhase == Close::Base; }   // the arm goes out to the background place
bool  closeWantsBase();
bool armBusy() { return picker.active() || placer.active() || armHoming || side.active() || closeArm(); }   // something drives the arm by itself
bool pickOn  = cfg::PICK_DEFAULT;   // P: pick after each cube line-up
bool holding = false;               // the jaws hold a cube: line following goes past other cubes

void stopFollow(uint32_t now, const __FlashStringHelper* why = nullptr) {   // a key or a cube
    cancelTurn();
    follower.stop(now);
    stopSpeedCtl();
    for (uint8_t i = 0; i < N; ++i) pwm[i] = 0;
    applyPwm();
    printFollowResult(why);
    endScan();
}

// drive = false: p1..p3 go to the motors as they are (single motor keys, raw direction).
// drive = true: p1 / p2 are the left / right wheel in robot terms (+ = forward), through the wheel
// signs and, if on, the speed control. p3 = arm (slot 3).
void start(int16_t p1, int16_t p2, int16_t p3, uint16_t limitMs, uint32_t now, bool drive = false) {
    cancelTurn();
    if (follower.active()) stopFollow(now);
    endStep(now, F("a motor key"));
    cancelPick(F("a motor key"));
    stopSpeedCtl();
    runHeading0 = headingDeg;
    for (uint8_t i = 0; i < N; ++i) {
        runStart[i] = readPulses(i);
        lastPos[i]  = runStart[i];
    }
    running      = true;
    runStartMs   = now;
    runLimitMs   = limitMs;
    lastReportMs = now;
    pwm[2] = p3;
    if (drive) {
        driveWheels(p1, p2, now);
        out.print(F("# drive left "));
        out.print(p1);
        out.print(F(", right "));
        out.print(p2);
        out.print(F(" (+ = forward), speed control "));
        out.print(speedCtl ? F("ON") : F("OFF"));
    } else {
        pwm[0] = p1;
        pwm[1] = p2;
        applyPwm();
        out.print(F("# run "));
        out.print(p1);
        out.print(',');
        out.print(p2);
        out.print(',');
        out.print(p3);
    }
    out.print(F(" for "));
    out.print(limitMs);
    out.print(F(" ms"));
    desk::endReply(now);
}

void stopAll(uint32_t now, const __FlashStringHelper* why) {
    const bool wasCtl = ctlActive;
    stopSpeedCtl();
    for (uint8_t i = 0; i < N; ++i) pwm[i] = 0;
    applyPwm();
    if (!running) return;
    running = false;
    out.print(F("T,"));
    out.print(now - runStartMs);
    for (uint8_t i = 0; i < N; ++i) {
        out.print(',');
        out.print(readPulses(i) - runStart[i]);
    }
    out.println();
    if (imuOk) {
        out.print(F("# turned "));
        out.print(headingDeg - runHeading0, 1);
        out.println(F(" deg (IMU, + = left)"));
    }
    out.print(F("# stopped: "));
    out.println(why);
    if (readPulses(2) != runStart[2]) {
        out.print(F("# arm at "));
        out.print(armPos());
        out.print(F(" pulses from its inner end (OUT limit "));
        out.print(cfg::ARM_OUT_MAX_PULSES);
        out.println(')');
    }
    if (wasCtl) {
        printTrims();
        out.println();
    }
}

void report(uint32_t now) {
    const uint32_t dt = now - lastReportMs;
    lastReportMs = now;
    out.print(F("E,"));
    out.print(now);
    for (uint8_t i = 0; i < N; ++i) {
        out.print(',');
        out.print(pwm[i]);
    }
    long pos[N];
    for (uint8_t i = 0; i < N; ++i) {
        pos[i] = readPulses(i);
        out.print(',');
        out.print(pos[i]);
    }
    for (uint8_t i = 0; i < N; ++i) {
        out.print(',');
        out.print(dt > 0 ? (pos[i] - lastPos[i]) * 1000L / static_cast<long>(dt) : 0L);
        lastPos[i] = pos[i];
    }
    out.println();
}

// One ultrasonic ping (same method as hw_ultrasonic). Returns cm, 0 = no echo or not plugged in.
uint16_t usPings = 0, usEchoes = 0, usBusy = 0;   // this scan: pings, echoes, pings sent while the last one's
                                                  // answer had not ended yet (the sensor misses those)
float usNearestCm = 0.0f;   // this scan: the closest echo (0: none)
float usCm() {
    if (cfg::US_PORT == 0) return 0.0f;   // not plugged in: never drive a pin another part may use
    ++usPings;
    if (digitalRead(cfg::US_PIN) == HIGH) ++usBusy;
    pinMode(cfg::US_PIN, OUTPUT);
    digitalWrite(cfg::US_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(cfg::US_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(cfg::US_PIN, LOW);
    pinMode(cfg::US_PIN, INPUT);
    const uint32_t us = pulseIn(cfg::US_PIN, HIGH, cfg::US_TIMEOUT_US);
    const float cm = us / 58.0f;
    if (us > 0) {
        ++usEchoes;
        if (usNearestCm == 0.0f || cm < usNearestCm) usNearestCm = cm;
    }
    return cm;
}

// ---------- Cube scan while line following (o, src/core/scan.h) ----------
scan::Scanner scanner;
bool     scanOn     = cfg::US_PORT != 0;   // o switches it
bool     scanning   = false;               // following now: readings are along the line
uint32_t lastScanMs = 0;
float    scanX0     = 0.0f;

// How far the middle of the robot has rolled forward, cm (both wheels' encoders).
float travelledCm() {
    return 0.5f * static_cast<float>(fwdPulses(0) + fwdPulses(1)) * cfg::DRIVE_CM_PER_PULSE;
}

// Heading from the wheel encoders, degrees, + = turned left (counted since the last z: only changes
// matter). The scale uses the design wheel size and wheel base, but turning back to a heading
// measured the same way does not depend on it.
float headingEncDeg() {
    return static_cast<float>(fwdPulses(1) - fwdPulses(0)) * cfg::DRIVE_CM_PER_PULSE
           / cfg::WHEEL_BASE_CM * (180.0f / 3.14159265f);
}

scan::Params scanParams() {
    scan::Params p;
    p.minCm         = cfg::SCAN_MIN_VALID_CM;
    p.maxCm         = cfg::SCAN_MAX_CM;
    p.startReadings = cfg::SCAN_START_READINGS;
    p.startGaps     = cfg::SCAN_START_GAPS;
    p.weakHits      = cfg::SCAN_WEAK_HITS;
    p.weakWindow    = cfg::SCAN_WEAK_WINDOW;
    p.weakSpreadCm  = cfg::SCAN_WEAK_SPREAD_CM;
    p.coreBandCm    = cfg::SCAN_CORE_BAND_CM;
    p.centerBandCm  = cfg::SCAN_CENTER_BAND_CM;
    p.endMisses     = cfg::SCAN_END_MISSES;
    p.noiseMaxCm    = cfg::SCAN_NOISE_MAX_CM;
    p.solidHits     = cfg::SCAN_SOLID_HITS;
    p.cubeMaxCm     = cfg::SCAN_CUBE_MAX_CM;
    p.cubeRefCm     = cfg::SCAN_CUBE_REF_CM;
    p.cubeGrowPerCm = cfg::SCAN_CUBE_GROW_PER_CM;
    p.robotMinCm    = cfg::SCAN_ROBOT_MIN_CM;
    p.cubeMaxDistCm = cfg::SCAN_CUBE_MAX_DIST_CM;
    return p;
}

const __FlashStringHelper* kindName(scan::Kind k) {
    switch (k) {
        case scan::Kind::Noise:    return F("NOISE");
        case scan::Kind::Cube:     return F("CUBE");
        case scan::Kind::Obstacle: return F("OBSTACLE");
        case scan::Kind::Robot:    return F("ROBOT");
        case scan::Kind::Far:      return F("FAR");
    }
    return F("?");
}

// Following has begun: start a new scan leg.
void beginScan(uint32_t now) {
    if (!scanOn) return;
    scanner.setParams(scanParams());
    scanner.reset();
    scanX0     = travelledCm();
    lastScanMs = now - cfg::SCAN_PERIOD_MS;   // first reading at once
    scanning   = true;
    usPings = usEchoes = usBusy = 0;
    usNearestCm = 0.0f;
}

void printObject(uint32_t now, const scan::Object& o) {
    out.print(F("O,"));
    out.print(now);
    out.print(',');
    out.print(kindName(o.kind));
    out.print(',');
    out.print(o.width, 1);
    out.print(',');
    out.print(o.core, 1);
    out.print(',');
    out.print(o.dist, 1);
    out.print(',');
    out.print(o.xFirst, 1);
    out.print(',');
    out.print(o.xLast, 1);
    out.print(',');
    out.print(o.readings);
    out.print(',');
    out.println(o.faint ? 1 : 0);
    out.print(F("# "));
    out.print(kindName(o.kind));
    out.print(o.faint ? F(" (faint echoes): seen ") : F(": seen "));
    out.print(o.width, 1);
    out.print(F(" cm wide ("));
    out.print(o.readings);
    out.print(F(" readings), core "));
    out.print(o.core, 1);
    out.print(F(" cm, at "));
    out.print(o.dist, 1);
    out.print(F(" cm (a cube's core there: at most "));
    out.print(scan::cubeMaxAt(scanner.params(), o.dist), 1);
    out.print(F(" cm)"));
    sendScanObject(o);
}

// Following has ended: an object still in view is reported as it was.
void endScan() {
    if (!scanning) return;
    scanning = false;
    out.print(F("# ultrasonic: "));
    out.print(usPings);
    out.print(F(" pings, echoes "));
    out.print(usEchoes);
    out.print(F(", sent while still busy "));
    out.println(usBusy);
    sendScanEnd();
    if (scanner.flush()) {
        printObject(millis(), scanner.object());
        out.println(F(" - still in view when the robot stopped, not finished"));
    }
}

// While following: one reading every SCAN_PERIOD_MS. Returns true when a CUBE has passed.
bool updateScan(uint32_t now) {
    if (!scanning || now - lastScanMs < cfg::SCAN_PERIOD_MS) return false;
    lastScanMs = now;
    const float x   = travelledCm() - scanX0;
    const float cm  = usCm();
    // While the gyro is away its heading stays where it was; the encoders' heading counts from another zero (18 Dec).
    const float hdg = gyroRun ? headingDeg : headingEncDeg();
    out.print(F("U,"));
    out.print(now);
    out.print(',');
    out.print(cm, 1);
    out.print(',');
    out.print(x, 1);
    out.print(',');
    out.println(hdg, 1);
    const bool wasSeeing = scanner.seeing();
    if (!scanner.update(x, cm, hdg)) {
        if (!wasSeeing && scanner.seeing()) {
            out.print(scanner.object().faint ? F("# faint echoes at ") : F("# something at "));
            out.print(scanner.closest(), 1);
            out.println(F(" cm: measuring its width while driving past"));
        }
        return false;
    }
    const scan::Object& o = scanner.object();
    printObject(now, o);
    switch (o.kind) {
        case scan::Kind::Cube:
            out.print(F(" -> its middle is now "));
            out.print(x - o.centre(), 1);
            out.println(holding ? F(" cm behind the ultrasonic") : F(" cm behind the ultrasonic. STOP"));
            return true;
        case scan::Kind::Noise:
            out.println(F(" -> too small for a cube (stray echo), ignored"));
            return false;
        case scan::Kind::Obstacle:
            out.println(F(" -> not a cube (too wide), following on"));
            return false;
        case scan::Kind::Robot:
            out.println(F(" -> robot-sized, not a cube, following on"));
            return false;
        case scan::Kind::Far:
            out.println(F(" -> farther than any cube in a deposit, following on"));
            return false;
    }
    return false;
}

// ---------- After a CUBE: line-up (j), straighten (y), check (src/core/align.h) ----------
// 1. LINE-UP: the scan knows where the cube's middle is (x, the same cm as the U lines). The robot
//    drives until the middle of the gripper jaws, cfg::GRIP_BEHIND_US_CM behind the ultrasonic, is
//    level with it.
// 2. STRAIGHTEN: the robot zig-zags on the line's edge, so it stops a few degrees off the line, and
//    the arm reaches ~18 cm sideways: 5 deg off = the jaws ~1.6 cm along the line. The line's
//    direction = the robot's mean heading (wheel encoders) over the last 1.5 s of following; the
//    robot turns on the spot back to it.
// 3. CHECK: the line-up again (turning on the spot can move the robot a little; usually 0 moves).
// One Aligner does all three, in cm (1, 3) or degrees (2). Plain PWM, NOT the wheel speed control:
// its trims are learned for line following, and these short slow moves would teach it wrong ones.
enum class Step : uint8_t { None, LineUp, Turn, Check, Zone, Nudge, Retreat, Aim, Undo, Unaim };
// Nudge: back to the cube's middle while the arm goes out. Zone: the auto-test's last cm to Habitat.
// Retreat, Aim, Undo, Unaim: a close cube (src/core/close_cube.h): back up, turn right at it, then after the pick
// drive back to where it turned and turn back to the line's heading.
bool turning(Step s) { return s == Step::Turn || s == Step::Aim || s == Step::Unaim; }   // in degrees, on the spot
bool closeStep(Step s) { return s == Step::Retreat || s == Step::Aim || s == Step::Undo || s == Step::Unaim; }

void  closeStepEnded(uint32_t now, Step s, bool done, float toGo);
void  closeAfterPick(uint32_t now);
void  closeBack(uint32_t now);
align::Aligner mover;
Step         step            = Step::None;
bool         alignOn         = cfg::ALIGN_DEFAULT;        // j switches the whole thing
bool         straightenOn    = cfg::STRAIGHTEN_DEFAULT;   // y switches steps 2 and 3
uint32_t     stepStartMs     = 0;
uint32_t     lastStepMs      = 0;
uint32_t     lastStepPrintMs = 0;
align::State lastStepState   = align::State::Idle;
int8_t       turnLastDir     = 0;      // last non-zero spin direction during Step::Turn (+1 left, -1 right)
int8_t       turnBrakeDir    = 0;      // active gyro-brake direction during Step::Turn (0 = not braking)
uint32_t     turnBrakeEndMs  = 0;
uint16_t     cubeStops       = 0;      // numbered, so a ruler result can be given for each one
float        cubeX           = 0.0f;   // the cube's middle (scan x, cm)
float        cubeDist        = 0.0f;   // its distance from the ultrasonic (about the arm's reach)
bool         lineUpOk        = false;  // the last line-up / check ended DONE: the jaws are at the cube

// Target heading for post-cube orientation: the IMU (or encoder) heading logged at the cube's centre.
float lineDir     = 0.0f;    // frozen when a cube stops the robot
bool  lineDirOk   = false;
bool  lineDirGyro = false;   // true = lineDir uses calibrated IMU gyro, false = wheel encoders

float straightenHeading() { return lineDirGyro ? headingDeg : headingEncDeg(); }

align::Params lineUpParams() {
    align::Params p;
    p.toleranceCm = cfg::ALIGN_TOLERANCE_CM;
    p.movePwm     = cfg::ALIGN_PWM;
    p.slowPwm     = cfg::ALIGN_SLOW_PWM;
    p.slowZoneCm  = cfg::ALIGN_SLOW_ZONE_CM;
    p.coastCm     = cfg::ALIGN_COAST_CM;
    p.minMoveCm   = cfg::ALIGN_MIN_MOVE_CM;
    p.boostPwm    = cfg::ALIGN_BOOST_PWM;
    p.maxPwm      = cfg::ALIGN_MAX_PWM;
    p.stallMs     = cfg::ALIGN_STALL_MS;
    p.stillCm     = cfg::ALIGN_STILL_CM;
    p.stillMs     = cfg::ALIGN_STILL_MS;
    p.maxMoves    = cfg::ALIGN_MAX_MOVES;
    p.timeoutMs   = cfg::ALIGN_TIMEOUT_MS;
    p.maxCm       = cfg::ALIGN_MAX_CM;
    return p;
}

align::Params turnParams() {   // the same, in degrees of heading
    align::Params p = lineUpParams();
    p.toleranceCm = cfg::TURN_TOLERANCE_DEG;
    p.movePwm     = cfg::TURN_PWM;
    p.slowPwm     = cfg::TURN_SLOW_PWM;
    p.slowZoneCm  = cfg::TURN_SLOW_ZONE_DEG;
    p.coastCm     = cfg::TURN_COAST_DEG;
    p.minMoveCm   = cfg::TURN_MIN_MOVE_DEG;
    p.stillCm     = cfg::TURN_STILL_DEG;
    p.maxCm       = cfg::TURN_MAX_DEG;
    return p;
}

const __FlashStringHelper* alignStateName(align::State s) {
    switch (s) {
        case align::State::Idle:   return F("IDLE");
        case align::State::Settle: return F("SETTLE");
        case align::State::Move:   return F("MOVE");
        case align::State::Done:   return F("DONE");
        case align::State::Failed: return F("FAILED");
    }
    return F("?");
}

float alignX() { return travelledCm() - scanX0; }   // same x as the scan's U lines

float stepPos() { return turning(step) ? straightenHeading() : alignX(); }

// + = forward (line-up, check) or + = turn left on the spot (straighten). Plain PWM, wheel signs.
void stepDrive(int16_t req) {
    const int16_t left = turning(step) ? -req : req;
    pwm[0] = left * wheelSign[0];
    pwm[1] = req * wheelSign[1];
    if (step != Step::Nudge && step != Step::Retreat) pwm[2] = 0;   // the arm stays off while the wheels drive
    applyPwm();
}

void printStepLine(uint32_t now, float pos, int16_t req) {
    out.print(turning(step) ? F("S,") : F("A,"));
    out.print(now);
    out.print(',');
    out.print(alignStateName(mover.state()));
    out.print(',');
    out.print(pos, 2);
    out.print(',');
    out.print(mover.target(), 2);
    out.print(',');
    out.print(mover.target() - pos, 2);
    out.print(',');
    out.println(req);
}

// Starts one step from where the robot is now (it may still be rolling).
void beginStep(uint32_t now, Step s, float target) {
    stopSpeedCtl();
    step = s;
    align::Params p = turning(s) ? turnParams() : lineUpParams();
    if (s == Step::Aim || s == Step::Unaim) p.maxCm = cfg::CLOSE_MAX_TURN_DEG + 10.0f;
    mover.setParams(p);
    mover.start(target, stepPos(), now);
    stepStartMs     = now;
    lastStepMs      = now;
    lastStepPrintMs = now;
    lastStepState   = mover.state();
    turnLastDir     = 0;
    turnBrakeDir    = 0;
}

void finishCube(uint32_t now) {
    out.print(F("# cube stop #"));
    out.print(cubeStops);
    out.print(F(" finished"));
    if (lineDirOk) {
        out.print(F(", the robot "));
        out.print(straightenHeading() - lineDir, 1);
        out.print(F(" deg off the line (+ = left)"));
    }
    out.print(F(". Ruler: jaws' middle vs the cube's middle, + = jaws AHEAD. Tell me \"#"));
    out.print(cubeStops);
    out.println(F(": +1.0\" (or -)"));
    if (!pickOn) return;
    if (!lineUpOk && !pickArmOut) {
        out.println(F("# pick: skipped, the line-up did not end DONE (0 picks from here anyway)"));
        if (closeOn()) closeBack(now);
        return;
    }
    if (!startPick(now, !autoTest.active() && !closeOn(), true) && closeOn()) closeBack(now);   // the auto-test turns round instead of following on;
                                                              // a close cube: first back onto the line
}

void endStep(uint32_t now, const __FlashStringHelper* why);

void startTurn(uint32_t now) {
    if (!lineDirOk) {
        out.println(F("# straighten: skipped, it followed too briefly to know the line's direction "
                      "(start at least 30 cm before the cube)"));
        finishCube(now);
        return;
    }
    if (lineDirGyro && !gyroFresh(now)) {
        out.println(F("# straighten: skipped, IMU gyro not fresh"));
        finishCube(now);
        return;
    }
    const float off   = straightenHeading() - lineDir;             // + = pointing left of the line
    if (off <= cfg::STRAIGHTEN_MIN_DEG && off >= -cfg::STRAIGHTEN_MIN_DEG) {
        out.print(F("# straighten: not needed, only "));
        out.print(off, 1);
        out.println(F(" deg off (+ = left)"));
        finishCube(now);
        return;
    }
    const float ahead = -cubeDist * off * (3.14159265f / 180.0f);  // jaws' shift at the cube, + = ahead
    out.print(F("# straighten ("));
    out.print(lineDirGyro ? F("IMU") : F("encoders"));
    out.print(F("): the robot points "));
    out.print(off < 0.0f ? -off : off, 1);
    out.print(off < 0.0f ? F(" deg RIGHT") : F(" deg LEFT"));
    out.print(F(" of the line: at the cube ("));
    out.print(cubeDist, 0);
    out.print(F(" cm) that puts the jaws ~"));
    out.print(ahead < 0.0f ? -ahead : ahead, 1);
    out.println(ahead < 0.0f ? F(" cm short. Turning back on the spot")
                             : F(" cm ahead. Turning back on the spot"));
    beginStep(now, Step::Turn, lineDir);
    out.println(F("# S,t,state,heading deg,line deg,to go deg,PWM request (+ = turn left)"));
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);
}

void startCheck(uint32_t now) {
    beginStep(now, Step::Check, cubeX + cfg::GRIP_BEHIND_US_CM);
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);
}

void endStep(uint32_t now, const __FlashStringHelper* why) {
    if (step == Step::None) return;
    const Step  s   = step;
    const float pos = stepPos();
    turnLastDir  = 0;
    turnBrakeDir = 0;
    stepDrive(0);
    printStepLine(now, pos, 0);
    step = Step::None;
    const bool  done = mover.state() == align::State::Done;
    const float toGo = mover.target() - pos;
    const bool  turn = turning(s);
    out.print(closeStep(s) ? F("# close cube ") : turn ? F("# straighten ")
              : (s == Step::Check ? F("# check ") : s == Step::Zone ? F("# Habitat ") : F("# line-up ")));
    if (why) {   // a key: stop here
        out.print(F("stopped: "));
        out.println(why);
        closeEnd();
        return;
    }
    if (closeStep(s)) return closeStepEnded(now, s, done, toGo);
    if (done) {
        out.print(F("DONE: "));
        if (turn) {
            out.print(toGo < 0.0f ? -toGo : toGo, 1);
            out.print(F(" deg off the line"));
        } else {
            out.print(F("jaws "));
            out.print(toGo < 0.0f ? -toGo : toGo, 1);
            out.print(toGo < 0.0f ? F(" cm AHEAD of") : F(" cm short of"));
            out.print(s == Step::Zone ? F(" Habitat's middle (encoders)") : F(" the cube's middle (encoders)"));
        }
    } else {
        out.print(F("FAILED: "));
        switch (mover.why()) {
            case align::Why::TooFar:
                out.print(turn ? F("more than TURN_MAX_DEG off: the line's direction must be wrong, did not turn")
                               : F("target too far away, did not move"));
                break;
            case align::Why::TooManyMoves: out.print(F("still not there after the last move")); break;
            case align::Why::Timeout:      out.print(F("time up (robot stuck, or PWM too low?)")); break;
            default:                       out.print(F("?")); break;
        }
        out.print(F(", "));
        out.print(toGo, 1);
        out.print(turn ? F(" deg to go") : F(" cm to go"));
    }
    out.print(F(" ("));
    out.print(mover.moves());
    out.print(F(" moves in "));
    out.print(now - stepStartMs);
    out.print(F(" ms, learned roll-on "));
    out.print(mover.coast(), 2);
    out.print(turn ? F(" deg, last PWM ") : F(" cm, last PWM "));
    out.print(mover.pwm());
    out.println(')');
    if (!turn) lineUpOk = done;
    if (s == Step::Zone || s == Step::Nudge) return;   // updateAuto() goes on; the pick is already running
    // What comes next
    if (s == Step::LineUp && done && straightenOn) startTurn(now);
    else if (s == Step::Turn) startCheck(now);   // even after a failed turn: put x right again
    else finishCube(now);
}

bool startSide(uint32_t now);
bool startClose(uint32_t now);

// A CUBE has stopped line following: start the line-up (then turn back to the IMU heading logged
// at the cube's centre, and check).
void startAfterCube(uint32_t now, const scan::Object& o) {
    ++cubeStops;
    cubeX       = o.centre() + cfg::SCAN_CUBE_LATER_CM;
    cubeDist    = o.dist;
    lineDir     = o.centerHeading;
    lineDirGyro = gyroRun && gyroSoon(now);
    lineDirOk   = true;
    sideBroke   = false;
    sideDir     = lineDir;
    closeEnd();
    if (pickOn && cubeDist < cfg::CLOSE_CUBE_CM && startClose(now)) return;   // false: as for any other cube
    if (pickOn && startSide(now)) return;   // false: no gyro or colour sensor, then line up where the ultrasonic heard it
    const long walkedPulses = static_cast<long>((alignX() - cubeX) / cfg::DRIVE_CM_PER_PULSE + 0.5f);
    beginStep(now, Step::LineUp, cubeX + cfg::GRIP_BEHIND_US_CM);
    out.print(F("# cube stop #"));
    out.print(cubeStops);
    out.print(F(": cube middle at x = "));
    out.print(cubeX, 1);
    out.print(F(" cm (walked "));
    out.print(walkedPulses);
    out.print(F(" pulses past it, heading "));
    out.print(lineDir, 1);
    out.print(lineDirGyro ? F(" deg IMU), jaws ") : F(" deg enc), jaws "));
    out.print(cfg::GRIP_BEHIND_US_CM, 1);
    out.print(F(" cm behind the ultrasonic -> line-up: drive to x = "));
    out.print(mover.target(), 1);
    out.print(F(" cm (now "));
    out.print(stepPos(), 1);
    out.println(straightenOn ? F(" cm, still rolling), then orient to cube heading. s or space stops")
                             : F(" cm, still rolling). s or space stops"));
    out.println(F("# A,t,state,x cm,target cm,to go cm (+ = forward),PWM request (+ = forward)"));
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);   // refused (target too far)
}

void updateStep(uint32_t now) {
    if (step == Step::None || now - lastStepMs < cfg::ALIGN_PERIOD_MS) return;
    lastStepMs = now;
    if (turning(step) && lineDirGyro && !gyroFresh(now)) {   // a turn by the gyro: wait for it, never turn blind (18 Dec: every turn)
        stepDrive(0);
        if (now - lastImuMs > cfg::GYRO_LOST_MS) endStep(now, F("the gyro does not answer"));
        return;
    }
    const float pos = stepPos();
    if (turning(step) && turnBrakeDir != 0) {
        const bool stillSpinning = lineDirGyro && gyroFresh(now)
                                && (turnBrakeDir * yawRateDegS > cfg::TURN_BRAKE_STOP_DPS);
        if (stillSpinning && static_cast<int32_t>(now - turnBrakeEndMs) < 0) {
            stepDrive(static_cast<int16_t>(-turnBrakeDir * cfg::TURN_BRAKE_PWM));
            return;
        }
        turnBrakeDir = 0;
        stepDrive(0);
    }
    const int16_t req = mover.update(pos, now);
    if (turning(step)) {
        if (mover.state() == align::State::Move && req != 0) {
            turnLastDir = req > 0 ? 1 : -1;
        } else if (lastStepState == align::State::Move && mover.state() == align::State::Settle
                   && lineDirGyro && gyroFresh(now) && turnLastDir != 0
                   && (turnLastDir * yawRateDegS > cfg::TURN_BRAKE_STOP_DPS)) {
            turnBrakeDir   = turnLastDir;
            turnBrakeEndMs = now + cfg::TURN_BRAKE_MAX_MS;
            const int16_t brakeReq = static_cast<int16_t>(-turnBrakeDir * cfg::TURN_BRAKE_PWM);
            stepDrive(brakeReq);
            lastStepState   = mover.state();
            lastStepPrintMs = now;
            printStepLine(now, pos, brakeReq);
            return;
        }
    }
    stepDrive(req);
    if (!mover.active()) {
        endStep(now, nullptr);
        return;
    }
    if (mover.state() != lastStepState || now - lastStepPrintMs >= cfg::FOLLOW_REPORT_MS) {
        lastStepState   = mover.state();
        lastStepPrintMs = now;
        printStepLine(now, pos, req);
    }
}

// ---------- Line following: start and run ----------
linefollow::Params followParams() {
    linefollow::Params p;
    p.wantEdge       = cfg::FOLLOW_EYE_ON_LINE == 'R' ? linefollow::Edge::LineUnderRightEye
                     : cfg::FOLLOW_EYE_ON_LINE == 'L' ? linefollow::Edge::LineUnderLeftEye
                                                      : linefollow::Edge::None;
    p.eyesWide        = cfg::LINE_EYES_WIDER_THAN_LINE;
    p.searchPwm       = cfg::FOLLOW_SEARCH_PWM;
    p.finePwm         = cfg::FOLLOW_SEARCH_FINE_PWM;
    p.searchTimeoutMs = cfg::FOLLOW_SEARCH_TIMEOUT_MS;
    p.eyeGapDeg       = cfg::FOLLOW_EYE_GAP_DEG;
    p.sweepDeg        = gyroRun ? cfg::FOLLOW_SWEEP_DEG : 0.0f;   // calibrated gyro: sweep by real heading
    p.sweepPulses     = cfg::FOLLOW_SWEEP_PULSES;                 // fallback: sweep by wheel pulses
    p.seekHoldMs      = 0;                                        // hand off straight to forward following
    p.basePwm        = speedPwm;
    p.softPwm        = cfg::FOLLOW_SOFT_PWM[steerIdx];
    p.hardPwm        = cfg::FOLLOW_HARD_PWM[steerIdx];
    p.runMs          = cfg::FOLLOW_RUN_MS[runIdx];
    p.lostMs         = cfg::FOLLOW_LOST_MS;
    p.blackMs        = cfg::FOLLOW_BLACK_MS;
    p.maxTurnDeg     = gyroRun ? cfg::FOLLOW_MAX_TURN_DEG : 0.0f;
    p.biasPwmPerS    = cfg::FOLLOW_BIAS_PWM_PER_S;
    p.biasMaxPwm     = cfg::FOLLOW_BIAS_MAX_PWM;
    p.edgeBiasWeight = cfg::FOLLOW_EDGE_BIAS_WEIGHT;
    if (steerIdx == cfg::FOLLOW_STEER_DEFAULT) {
        p.settleMs       = cfg::FOLLOW_SETTLE_MS;
        p.settledSoftPwm = cfg::FOLLOW_SETTLED_SOFT_PWM;
    }
    p.rescueMs       = cfg::FOLLOW_RESCUE_MS;
    p.rescuePwm      = cfg::FOLLOW_RESCUE_PWM;
    p.rescue2Ms      = cfg::FOLLOW_RESCUE2_MS;
    return p;
}

// rolling: the start move hands over with the wheels turning. Nothing long may be printed then: 500
// characters block the program 50-100 ms, and the robot keeps turning meanwhile (15 Dec). onStripe: no search.
void startFollow(uint32_t now, bool rolling = false, bool onStripe = false, bool farSide = false) {
    if (running) stopAll(now, F("line following starts"));
    lineTurn.cancel();
    gyroRun = gyroFresh(now);
    damper.reset();
    follower.setParams(followParams());
    followEnc0[0]  = readPulses(0);
    followEnc0[1]  = readPulses(1);
    followHeading0 = headingDeg;
    follower.start(now, followEnc0[0], followEnc0[1], headingDeg);
    if (onStripe) follower.startOn(now, linefollow::Edge::LineUnderLeftEye, headingDeg, farSide);
    lastFollowMs      = now - cfg::FOLLOW_PERIOD_MS;   // first update at once
    lastFollowPrintMs = now;
    lastPhase         = linefollow::Phase::Search;
    if (rolling) return;

    const linefollow::Params& p = follower.params();
    out.print(F("# line following: search +-"));
    out.print(cfg::FOLLOW_SWEEP_DEG, 0);
    if (p.sweepDeg > 0.0f) {
        out.print(F(" deg (IMU), hold "));
    } else {
        out.print(F(" deg ("));
        out.print(p.sweepPulses);
        out.print(F(" pulses, no IMU), hold "));
    }
    out.print(p.seekHoldMs);
    out.print(F(" ms, then follow for "));
    out.print(p.runMs / 1000);
    out.print(F(" s at PWM "));
    out.print(p.basePwm);
    out.print(F(", steering "));
    out.print(steerIdx + 1);
    out.print(F(" (soft "));
    out.print(p.softPwm);
    if (p.settleMs) {
        out.print(F(" -> settled "));
        out.print(p.settledSoftPwm);
        out.print(F(" after "));
        out.print(p.settleMs);
        out.print(F(" ms"));
    }
    out.print(F(", hard "));
    out.print(p.hardPwm);
    out.print(F(", bias up to "));
    out.print(p.biasMaxPwm);
    out.print(F(" [edge weight "));
    out.print(p.edgeBiasWeight, 2);
    out.print(F("], rescue "));
    out.print(p.rescuePwm);
    out.print(F(" after "));
    out.print(p.rescueMs);
    out.print(F(" ms off, "));
    out.print(p.hardPwm);
    out.print(F(" after "));
    out.print(p.rescue2Ms);
    out.print(F(" ms)"));
    out.print(gyroRun ? F(", gyro ready") : F(", encoder mode (c calibrates gyro)"));
    if (gyroRun && p.settleMs) out.print(F(" + yaw damping"));
    if (turnRequested) {
        out.print(F(", then 180-deg turn onto stripe (cube scan skipped for G)"));
    } else if (scanOn) {
        out.print(F(", cube scan ON ("));
        out.print(cfg::SCAN_MIN_VALID_CM, 0);
        out.print('-');
        out.print(cfg::SCAN_MAX_CM, 0);
        out.print(F(" cm; stops at a cube: up to "));
        out.print(cfg::SCAN_CUBE_MAX_CM, 1);
        out.print(F(" cm wide at "));
        out.print(cfg::SCAN_CUBE_REF_CM, 0);
        out.print(F(" cm away, "));
        out.print(cfg::SCAN_CUBE_MAX_CM + cfg::SCAN_CUBE_GROW_PER_CM * (20.0f - cfg::SCAN_CUBE_REF_CM), 1);
        out.print(F(" at 20 cm; nothing past "));
        out.print(cfg::SCAN_CUBE_MAX_DIST_CM, 0);
        out.print(F(" cm)"));
    } else {
        out.print(F(", cube scan OFF"));
    }
    out.print(F(". s or space stops"));
    desk::endReply(now);
    out.println(F("# L,t,place,left eye,right eye,pwm left,pwm right,heading   (B = black, W = white)"));
    if (scanOn && !turnRequested) {
        out.println(F("# U,t,cm,x_cm = ultrasonic while following   "
                      "O,t,kind,width seen,core width,distance,x first,x last,readings,faint = an object"));
    }
}

const __FlashStringHelper* turnStateName(linefollow::LineTurn::State s) {
    using State = linefollow::LineTurn::State;
    switch (s) {
        case State::Brake:   return F("BRAKE");
        case State::Spin:    return F("SPIN");
        case State::Verify:  return F("VERIFY");
        case State::Aligned: return F("ALIGNED");
        case State::Missed:  return F("MISSED");
        case State::Fault:   return F("FAULT");
        default:             return F("IDLE");
    }
}

// T line of the 180-deg turn: when the eyes or the state change, and every FOLLOW_REPORT_MS.
void printTurnLine(uint32_t now, linefollow::Eyes eyes, linefollow::Wheels w) {
    const auto st = lineTurn.state();
    if (st == lastTurnState && eyes.leftBlack == lastTurnEyes.leftBlack &&
        eyes.rightBlack == lastTurnEyes.rightBlack && now - lastTurnPrintMs < cfg::FOLLOW_REPORT_MS) return;
    lastTurnState   = st;
    lastTurnEyes    = eyes;
    lastTurnPrintMs = now;
    out.print(F("T,"));
    out.print(now);
    out.print(',');
    out.print(turnStateName(st));
    out.print(',');
    out.print(lineTurn.angle(headingDeg), 1);
    out.print(eyes.leftBlack ? F(",B,") : F(",W,"));
    out.print(eyes.rightBlack ? 'B' : 'W');
    out.print(',');
    out.print(w.left);
    out.print(',');
    out.println(w.right);
}

void updateFollow(uint32_t now) {
    if (lineTurn.active()) {
        if (now - lastFollowMs < cfg::FOLLOW_PERIOD_MS) return;
        lastFollowMs = now;
        const auto eyes = readEyes();
        const auto w = lineTurn.update(now, fwdPulses(0), fwdPulses(1), eyes,
                                       headingDeg, gyroFresh(now));
        if (w.left || w.right) {
            pwm[2] = 0;
            driveWheels(w.left, w.right, now);
        } else if (ctlActive || pwm[0] || pwm[1]) {
            stopSpeedCtl();
            pwm[0] = pwm[1] = 0;
            applyPwm();
        }
        if (lineTurn.state() != linefollow::LineTurn::State::Brake) printTurnLine(now, eyes, w);
        if (!lineTurn.active()) {
            using State = linefollow::LineTurn::State;
            // Which side the gripper faces now (a turn that stopped before half way did not change it).
            if (lineTurn.usesGyro() ? lineTurn.angle(headingDeg) > 90.0f : lineTurn.state() != State::Fault)
                facingPickup = !facingPickup;
            if (lineTurn.usesGyro() && lineTurn.state() != State::Fault) {
                out.print(F("# measured turn deg "));
                out.println(lineTurn.angle(headingDeg), 1);
            }
            if (lineTurn.state() == State::Aligned) {
                out.println(lineTurn.rolledPast() ? F("# 180-deg turn DONE: rolled a little past the stripe, following steers back")
                                                  : F("# 180-deg turn DONE: left eye back on stripe"));
            }
            else if (lineTurn.state() == State::Fault) out.println(F("# 180-deg turn FAILED: sensor fault, stall or timeout"));
            else out.println(F("# 180-deg turn MISSED: stripe not confirmed in window"));
        }
        return;
    }
    if (!follower.active() || now - lastFollowMs < cfg::FOLLOW_PERIOD_MS) return;
    lastFollowMs = now;
    if (follower.phase() == linefollow::Phase::Search && gyroRun && !gyroFresh(now)) {
        if (gyroSoon(now)) {   // a short dropout: stand still and wait for it (18 Dec)
            driveWheels(0, 0, now);
            return;
        }
        follower.stop(now);
    }
    linefollow::Wheels w =
        follower.update(now, readEyes(), readPulses(0), readPulses(1), headingDeg);
    if (gyroRun && gyroFresh(now)) w = damper.apply(w, follower, follower.followMs());
    // The follower speaks of "forward" along the line; driveWheels turns that into each motor's PWM
    // (wheel signs, and the speed control if on).
    pwm[2] = 0;   // the arm stays off while the wheels drive
    driveWheels(w.left * cfg::FOLLOW_DIRECTION, w.right * cfg::FOLLOW_DIRECTION, now);

    const linefollow::Phase ph = follower.phase();
    if (ph == linefollow::Phase::Follow && follower.place() == linefollow::Place::OnEdge)
        lastEdgeMs = now;
    if (ph == linefollow::Phase::Ended) {
        const bool wasCtl = ctlActive;
        stopSpeedCtl();
        printFollowLine(now, w);
        printFollowResult();
        endScan();
        if (wasCtl) {
            printTrims();
            out.println();
        }
        if (turnRequested) {
            turnRequested = false;
            const auto place = follower.place();
            if (follower.result() == linefollow::Result::TimeUp &&
                (place == linefollow::Place::OnEdge || place == linefollow::Place::OffNear) &&
                now - lastEdgeMs < cfg::FOLLOW_RESCUE_MS) {
                const bool left = facingPickup == cfg::LINE_TURN_OVER_PICKUP;
                out.print(F("# timed run complete, gripper facing "));
                out.print(facingPickup ? F("the PICK-UP areas") : F("our COLONY"));
                out.println(left ? F(": spinning 180 deg LEFT back onto stripe")
                                 : F(": spinning 180 deg RIGHT back onto stripe"));
                out.println(F("# T,t,state,deg turned,left eye,right eye,wheel left,wheel right (+ = forward)"));
                lastTurnState = linefollow::LineTurn::State::Idle;
                lineTurn.start(millis(), gyroRun && gyroFresh(now), left);
            } else {
                out.println(F("# 180-deg turn skipped: run did not finish cleanly on the stripe"));
            }
        }
        return;
    }
    if (ph != lastPhase) {
        out.println(follower.edge() == linefollow::Edge::LineUnderLeftEye
                        ? F("# line found: LEFT eye on the line (riding its right edge), following")
                        : F("# line found: RIGHT eye on the line (riding its left edge), following"));
        if (ph == linefollow::Phase::Follow && !turnRequested && autoTest.step() != autotest::Step::Return) {
            beginScan(now);
        }
    }
    if (!turnRequested && updateScan(now)) {
        const float behind = alignX() - scanner.object().centre();
        if (autoTest.active() && !autotest::AutoTest::inPickupArea(autoTest.cubeX(travelledCm(), behind))) {
            out.print(F("# AUTO: no pick-up area at x = "));
            out.print(autoTest.cubeX(travelledCm(), behind), 1);
            out.println(F(": not a cube, following on"));
        } else if (holding) {   // the jaws are full: report it, don't stop
            out.println(F("# (the jaws already hold a cube: following on)"));
        } else {
            const scan::Object o = scanner.object();   // a copy: stopping ends the scan
            stopFollow(now, alignOn ? F("CUBE found: lining the gripper up with it (g follows on)")
                                    : F("CUBE found, stopped next to it (g follows on)"));
            if (alignOn) startAfterCube(now, o);
            return;
        }
    }
    if (ph != lastPhase || follower.place() != lastPlace || now - lastFollowPrintMs >= cfg::FOLLOW_REPORT_MS) {
        lastPhase         = ph;
        lastPlace         = follower.place();
        lastFollowPrintMs = now;
        printFollowLine(now, w);
    }
}

// ---------- Start move (D): to the line, quarter circle onto it, then line following (src/core/line_join.h) ----------
uint32_t lastJoinPrintMs = 0;
linefollow::LineJoin::State lastJoinState = linefollow::LineJoin::State::Idle;

float joinHeading() { return gyroRun ? headingDeg : headingEncDeg(); }

void startJoin(uint32_t now, linefollow::LineJoin::Way way) {
    if (running) stopAll(now, F("start move"));
    gyroRun       = gyroFresh(now);
    lastFollowMs  = now;
    lastJoinState = linefollow::LineJoin::State::Idle;
    joiner.start(now, travelledCm(), joinHeading(), way);
    out.print(F("# start move: straight to the line (expected after ~"));
    out.print(cfg::AUTOTEST_START_LINE_GAP_CM, 1);
    out.print(way == linefollow::LineJoin::Way::Spot ? F(" cm), on until the axle is on it, turn right on the spot")
                                                     : F(" cm), right onto it, back up"));
    out.print(F(", then line following; heading from the "));
    out.println(gyroRun ? F("gyro") : F("ENCODERS (gyro not ready: c)"));
    out.println(F("# J,t,state,cm driven,deg turned right,left eye,right eye,wheel left,wheel right"));
}

void updateJoin(uint32_t now) {
    if (!joiner.active() || now - lastFollowMs < cfg::FOLLOW_PERIOD_MS) return;
    lastFollowMs = now;
    using State = linefollow::LineJoin::State;
    if (gyroRun && !gyroFresh(now) && gyroSoon(now)) {   // a short dropout: stand still and wait for it (18 Dec)
        driveWheels(0, 0, now);
        return;
    }
    const float dist    = travelledCm();
    const float heading = joinHeading();
    const auto  eyes    = readEyes();
    const auto  w       = joiner.update(now, dist, heading, !gyroRun || gyroFresh(now), eyes);
    if (joiner.active()) {
        pwm[2] = 0;
        driveWheels(w.left, w.right, now);
    }
    if (joiner.state() != lastJoinState || now - lastJoinPrintMs >= cfg::FOLLOW_REPORT_MS) {
        lastJoinState   = joiner.state();
        lastJoinPrintMs = now;
        out.print(F("J,"));
        out.print(now);
        out.print(joiner.state() == State::Drive ? F(",DRIVE,") : joiner.state() == State::Arc ? F(",ARC,")
                  : joiner.state() == State::Settle ? F(",SETTLE,") : joiner.state() == State::Axle ? F(",AXLE,")
                  : joiner.state() == State::Spin ? F(",SPIN,") : joiner.state() == State::Back ? F(",BACK,")
                  : joiner.state() == State::Done ? F(",DONE,") : F(",FAILED,"));
        out.print(joiner.driven(dist), 1);
        out.print(',');
        out.print(joiner.turned(heading), 1);
        out.print(eyes.leftBlack ? F(",B,") : F(",W,"));
        out.print(eyes.rightBlack ? 'B' : 'W');
        out.print(',');
        out.print(w.left);
        out.print(',');
        out.println(w.right);
    }
    if (joiner.active()) return;
    if (joiner.state() == State::Done) {
        out.println(joiner.onStripe() ? F("# start move DONE") : F("# start move DONE, stripe not seen"));   // short: see startFollow
        facingPickup = true;
        startFollow(now, true, joiner.onStripe());   // the wheels keep rolling into it
        return;
    }
    stopSpeedCtl();
    pwm[0] = pwm[1] = 0;
    applyPwm();
    using Why = linefollow::LineJoin::Why;
    out.print(F("# start move FAILED: "));
    out.println(joiner.why() == Why::NoLine ? F("no line found")
                : joiner.why() == Why::Stuck ? F("the wheels do not move (battery on?)")
                : joiner.why() == Why::Gyro ? F("the gyro stopped answering") : F("it did not turn far enough"));
}

// ---------- Gripper jaws (keys 4 / 5, 6 finds the output) ----------
// A plain 2-wire DC motor on one of the DC outputs next to the driver slots (which one: key 6 tries
// them in turn). No encoder: each push is timed, cfg::HW_GRIP_MS. Pins driven directly (see
// cfg::DC_OUT_* in config.h for why not Makeblock's DC motor class).
// The jaws' position is COUNTED: ms of closing minus ms of opening (0 = fully open, taken so at
// start-up ... cfg::GRIP_TRAVEL_MS = fully closed). 8 and the pick open only by that much.
uint8_t  gripOut     = cfg::GRIP_DC_OUT;
int16_t  gripPwmNow  = 0;
uint32_t gripStopMs  = 0;
uint32_t gripSinceMs = 0;
long     gripShutMs  = cfg::GRIP_TRAVEL_MS;   // how far the jaws are closed (taken as closed at start-up)

bool gripCloses(int16_t p) { return (p > 0) == (cfg::GRIP_CLOSE_SIGN > 0); }

void gripCount() {   // adds the time the jaws have been driven since the last change
    const uint32_t t = millis();
    if (gripPwmNow != 0 && gripOut == cfg::GRIP_DC_OUT) {
        const long d = static_cast<long>(t - gripSinceMs);
        gripShutMs += gripCloses(gripPwmNow) ? d : -d;
        if (gripShutMs < 0) gripShutMs = 0;
        if (gripShutMs > cfg::GRIP_TRAVEL_MS) gripShutMs = cfg::GRIP_TRAVEL_MS;
    }
    gripSinceMs = t;
}

void printJaws() {   // "jaws ~45 % closed (by the count)"
    out.print(F("jaws ~"));
    out.print(gripShutMs * 100L / cfg::GRIP_TRAVEL_MS);
    out.print(F(" % closed (by the count)"));
}

void gripRun(int16_t p) {   // + / - = the output's two directions (raw), 0 = off
    gripCount();
    const uint8_t d1 = cfg::DC_OUT_DIR1[gripOut];
    const uint8_t d2 = cfg::DC_OUT_DIR2[gripOut];
    pinMode(d1, OUTPUT);
    pinMode(d2, OUTPUT);
    if (p > 0) {
        digitalWrite(d2, LOW);
        digitalWrite(d1, HIGH);
        analogWrite(cfg::DC_OUT_PWM[gripOut], p);
    } else if (p < 0) {
        digitalWrite(d1, LOW);
        digitalWrite(d2, HIGH);
        analogWrite(cfg::DC_OUT_PWM[gripOut], -p);
    } else {
        digitalWrite(d1, LOW);
        digitalWrite(d2, LOW);
        analogWrite(cfg::DC_OUT_PWM[gripOut], 0);
    }
    gripPwmNow = p;
}

void gripPush(int16_t p, uint16_t ms, uint32_t now) {
    gripRun(p);
    gripStopMs = now + ms;
    out.print(F("# gripper "));
    if (gripOut == cfg::GRIP_DC_OUT) {   // the output it is on: say which way the jaws go
        out.print((p > 0) == (cfg::GRIP_CLOSE_SIGN > 0) ? F("CLOSE ") : F("OPEN "));
    }
    if (p > 0) out.print('+');
    out.print(p);
    out.print(F(" for "));
    out.print(ms);
    out.print(F(" ms on DC output "));
    out.print(cfg::DC_OUT_NAME[gripOut]);
    desk::endReply(now);
}

void gripStop() {
    if (gripPwmNow != 0) gripRun(0);
}

// 7 / 8: close or open fully, only by what is left by the count (never past fully open / closed).
void gripFull(bool close, uint32_t now) {
    const long ms = close ? cfg::GRIP_TRAVEL_MS - gripShutMs : gripShutMs;
    if (ms <= 0) {
        out.print(close ? F("# gripper: counted fully CLOSED already, not closing more")
                        : F("# gripper: counted fully OPEN already, not opening more (5 opens a bit, if they are not)"));
        desk::endReply(now);
        return;
    }
    gripPush(close ? cfg::GRIP_CLOSE_SIGN * cfg::HW_GRIP_PWM : -cfg::GRIP_CLOSE_SIGN * cfg::HW_GRIP_PWM,
             static_cast<uint16_t>(ms), now);
}

// J: the jaws are fully closed now (looked at by hand): the count starts again from there. Nothing moves.
void setJawsClosed(uint32_t now) {
    cancelPick(F("jaws zero"));
    gripStop();
    gripCount();
    gripShutMs = cfg::GRIP_TRAVEL_MS;
    holding    = false;
    out.print(F("# gripper: taken as fully CLOSED now. Only press J when it really is"));
    desk::endReply(now);
}

void updateGrip(uint32_t now) {
    if (picker.active() || placer.active() || side.active()) return;   // they time the jaws themselves
    if (gripPwmNow != 0 && static_cast<int32_t>(now - gripStopMs) >= 0) {
        gripRun(0);
        out.print(F("# gripper push done, "));
        printJaws();
        out.println();
    }
}

// ---------- Arm: 0 = fully in (start-up, 9, or the farthest in it has been) ----------
// The inner end is a hard stop, and driving the arm into it damages the rack (10 Dec), so nothing
// homes on it: e brings the arm in by short pushes, and whoever presses it stops once it is in.
// The pick stops cfg::ARM_IN_STOP_PULSES + margin before 0; loop() cuts OUT moves at
// cfg::ARM_OUT_MAX_PULSES (the OUT end has no stop at all).
void setArmZero(uint32_t now) {
    cancelTurn();
    if (follower.active()) stopFollow(now);
    endStep(now, F("arm zero"));
    cancelPick(F("arm zero"));
    stopAll(now, F("arm zero"));
    armZero = readPulses(2);
    out.print(F("# arm: taken as fully IN now (= 0). 3 = out (never past "));
    out.print(cfg::ARM_OUT_MAX_PULSES);
    out.print(F("), e = in (short pushes, NOT cut: stop once it is in). Only press 9 when it really is fully in"));
    desk::endReply(now);
}

// ---------- Colour sensor on the gripper (BH1745, I2C; the same set-up as hw_color) ----------
// Needs a port with I2C (6, 7 or 8): the port's pin 1 HIGH = white LEDs on, pin 2 LOW = powered.
// LED method (cfg::COLOR_GAIN_BITS = x16): while it is wanted (pick reaching, or C live), the LEDs are
// switched on / off right after each measurement (the chip makes one every 160 ms and says so with the
// VALID bit), so each new measurement and the one before are an on / off pair: on minus off = only our
// own LED light back, fitted as part background + a cube colour (src/core/color_id.h classifyMix).
// Otherwise the LEDs stay on.
static_assert(cfg::COLOR_PORT != cfg::US_PORT && cfg::COLOR_PORT != cfg::LINE_PORT,
              "the colour sensor's port is used by another part: fix the ports in config.h");
constexpr uint8_t COLOR_REG_SYSTEM_CONTROL = 0x40;
constexpr uint8_t COLOR_REG_MODE_CONTROL1  = 0x41;
constexpr uint8_t COLOR_REG_MODE_CONTROL2  = 0x42;
constexpr uint8_t COLOR_REG_MODE_CONTROL3  = 0x44;
constexpr uint8_t COLOR_REG_DATA           = 0x50;   // R, G, B, C: 8 bytes, little-endian pairs
constexpr uint8_t COLOR_REG_MANUFACTURER   = 0x92;

bool            colourOk     = false;
bool            colourLive   = false;
colorid::Params colourRefs;
bool            ledEngine    = false;   // switching the LEDs, reading pairs
bool            ledNow       = true;    // the LEDs during the measurement running now
bool            havePrev     = false;
bool            prevOn       = true;
bool            prevFresh    = false;   // the measurement before came with the VALID bit
bool            anyFresh     = false;   // the chip has said VALID at least once
uint8_t         skipPairs    = 0;       // pairs still to throw away (the first after a start is half / half)
uint16_t        prevMeas[4];
uint32_t        lastPollMs   = 0;
uint32_t        lastValidMs  = 0;
bool            validWarned  = false;
float           ledBase[4]   = {0, 0, 0, 0};   // the background (LED light back, nothing in front)
uint8_t         ledBaseN     = 0;

void colourPower() {   // setup: power and LEDs on (the chip needs a moment before it answers)
    pinMode(cfg::COLOR_POWER_PIN, OUTPUT);
    pinMode(cfg::COLOR_LED_PIN, OUTPUT);
    digitalWrite(cfg::COLOR_POWER_PIN, LOW);
    digitalWrite(cfg::COLOR_LED_PIN, HIGH);
    colourRefs.yellow  = {cfg::COLOR_REF_YELLOW[0], cfg::COLOR_REF_YELLOW[1], cfg::COLOR_REF_YELLOW[2]};
    colourRefs.blue    = {cfg::COLOR_REF_BLUE[0], cfg::COLOR_REF_BLUE[1], cfg::COLOR_REF_BLUE[2]};
    colourRefs.red     = {cfg::COLOR_REF_RED[0], cfg::COLOR_REF_RED[1], cfg::COLOR_REF_RED[2]};
    colourRefs.none    = {cfg::COLOR_REF_NONE[0], cfg::COLOR_REF_NONE[1], cfg::COLOR_REF_NONE[2]};
    colourRefs.maxDist = cfg::COLOR_MAX_DIST;
    colourRefs.minC    = cfg::COLOR_MIN_C;
    colourRefs.minLedC    = cfg::COLOR_MIN_LED_C;
    colourRefs.maxLedDist = cfg::COLOR_MAX_LED_DIST;
    colourRefs.maxMixErr   = cfg::COLOR_MAX_MIX_ERR;
    colourRefs.minMixRatio = cfg::COLOR_MIN_MIX_RATIO;
    colourRefs.minCubeC    = cfg::COLOR_MIN_CUBE_C;
}

bool colourInit() {
    uint8_t id = 0;
    if (!i2cRead(cfg::COLOR_I2C_ADDR, COLOR_REG_MANUFACTURER, &id, 1)) {
        out.print(F("# colour sensor: no answer at I2C 0x38 (port "));
        out.print(cfg::COLOR_PORT);
        out.println(cfg::COLOR_PORT >= 6 ? F(": check the cable)")
                                         : F(": this port has NO I2C wires. It must go to port 6, 7 or 8)"));
        return false;
    }
    out.print(F("# colour sensor: manufacturer id 0x"));
    out.print(id, HEX);
    out.println(id == 0xE0 ? F(" (ROHM BH1745, as expected), gain x16, LEDs on minus off") : F(" (unexpected!)"));
    return i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_SYSTEM_CONTROL, 0xC0)     // reset
        && i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL1, 0x00)      // 160 ms per measurement
        && i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL2, 0x10 | cfg::COLOR_GAIN_BITS)   // measuring on
        && i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL3, 0x02);     // datasheet: must be 0x02
}

const __FlashStringHelper* colourName(colorid::Colour c) {
    switch (c) {
        case colorid::Colour::Yellow: return F("YELLOW");
        case colorid::Colour::Blue:   return F("BLUE");
        case colorid::Colour::Red:    return F("RED");
        case colorid::Colour::None:   break;
    }
    return F("NONE");
}

void ledSet(bool on) {
    ledNow = on;
    digitalWrite(cfg::COLOR_LED_PIN, on ? HIGH : LOW);
}

// Stop and restart the BH1745's 160 ms integration from zero (clears VALID).
// Called right after switching the white LEDs so every measurement is 100% pure ON or pure OFF.
bool colourRestart() {
    return i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL2, cfg::COLOR_GAIN_BITS)
        && i2cWrite(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL2, 0x10 | cfg::COLOR_GAIN_BITS);
}

void ledEngineStart(uint32_t now) {
    ledEngine   = true;
    havePrev    = false;
    prevFresh   = false;
    skipPairs   = 0;
    ledSet(false);          // start with a clean LED-OFF measurement, then LED-ON
    colourRestart();
    lastValidMs = now;
    lastPollMs  = now;
}

void ledEngineStop() {
    ledEngine = false;
    ledSet(true);
}

uint32_t baseWantMs = 0;   // when the background was first wanted (0 = not yet)
void ledBaseReset() {
    for (uint8_t i = 0; i < 4; ++i) ledBase[i] = 0.0f;
    ledBaseN = 0;
    baseWantMs = 0;
}

// While the engine runs: wait for VALID, read the finished measurement, switch the LEDs and
// restart the 160 ms integration from zero for the next one. Pairs each reading with the one
// before it (pure ON minus pure OFF) and returns true with the classified colour.
float ledCubeC = 0.0f;   // the last reading: light back from the cube, 0 = no cube colour
bool ledEngineStep(uint32_t now, colorid::Colour& colour) {
    if (now - lastPollMs < cfg::COLOR_POLL_MS) return false;
    lastPollMs = now;
    uint8_t m2 = 0;
    if (!i2cRead(cfg::COLOR_I2C_ADDR, COLOR_REG_MODE_CONTROL2, &m2, 1)) {
        out.println(F("# colour sensor read failed (cable?): C or 0 retries"));
        colourOk = colourLive = false;
        ledEngineStop();
        return false;
    }
    const bool fresh = (m2 & 0x80) != 0;   // VALID: our restarted 160 ms measurement has finished
    if (!fresh) {
        if (now - lastValidMs < cfg::COLOR_VALID_WAIT_MS) return false;
        if (!validWarned) {
            validWarned = true;
            out.println(F("# colour: the chip never says VALID, reading by time instead"));
        }
    }
    uint8_t b[8];
    if (!i2cRead(cfg::COLOR_I2C_ADDR, COLOR_REG_DATA, b, sizeof(b))) return false;
    uint16_t v[4];
    for (uint8_t i = 0; i < 4; ++i) v[i] = static_cast<uint16_t>(b[2 * i] | (static_cast<uint16_t>(b[2 * i + 1]) << 8));
    if (!fresh && havePrev && v[0] == prevMeas[0] && v[1] == prevMeas[1] && v[2] == prevMeas[2] &&
        v[3] == prevMeas[3]) {
        return false;   // read by time, but the same measurement again: wait for the new one
    }
    if (fresh) anyFresh = true;
    const bool thisOn = ledNow;
    ledSet(!ledNow);        // switch LEDs, then restart a fresh 160 ms measurement from zero
    if (!colourRestart()) {
        out.println(F("# colour sensor write failed (cable?): C or 0 retries"));
        colourOk = colourLive = false;
        ledEngineStop();
        return false;
    }
    lastValidMs = now;
    const bool pair    = havePrev && prevOn != thisOn;
    const bool trusted = (fresh && prevFresh) || !anyFresh;   // both measured whole (VALID), if VALID works
    uint16_t on[4], off[4];
    for (uint8_t i = 0; i < 4; ++i) {
        on[i]  = thisOn ? v[i] : prevMeas[i];
        off[i] = thisOn ? prevMeas[i] : v[i];
        prevMeas[i] = v[i];
    }
    havePrev  = true;
    prevOn    = thisOn;
    prevFresh = fresh;
    if (!pair) return false;
    if (skipPairs > 0) {   // the first pair after a start: one of them was half on, half off
        --skipPairs;
        return false;
    }
    bool sat = false;
    float d[4];
    for (uint8_t i = 0; i < 4; ++i) {
        if (on[i] == 0xFFFF) sat = true;
        d[i] = static_cast<float>(on[i]) - static_cast<float>(off[i]);
        if (d[i] < 0.0f) d[i] = 0.0f;
    }
    // The first good readings (pick: once the arm is out a little; C live: at once) = the background.
    bool baseReading = false;
    const bool wantBase = closeArm() ? closeWantsBase() : side.active() ? side.wantsBase()
                        : picker.wantsColour() ? picker.arm() >= cfg::PICK_LOOK_FROM_PULSES : colourLive;
    if (wantBase && ledBaseN < cfg::COLOR_BASE_READINGS && trusted && !sat) {
        for (uint8_t i = 0; i < 4; ++i) ledBase[i] += d[i] / cfg::COLOR_BASE_READINGS;
        ++ledBaseN;
        baseReading = true;
        if (ledBaseN == cfg::COLOR_BASE_READINGS) {
            out.print(F("# colour: background (LED light back with nothing in front) R,G,B,C = "));
            for (uint8_t i = 0; i < 4; ++i) {
                out.print(ledBase[i], 0);
                out.print(i < 3 ? ',' : ' ');
            }
            out.println(F("- each reading = part of it + a cube colour"));
            // Searching for a cube: it must be the plain mat, not a cube or a deposit's edge line under the sensor (18 Dec).
            if (!colourLive && !colorid::looksLikeMat(ledBase, cfg::COLOR_MAT_BASE, cfg::COLOR_MAT_RATIO_TOL,
                                                      cfg::COLOR_MAT_C_LOW, cfg::COLOR_MAT_C_HIGH)) {
                for (uint8_t i = 0; i < 4; ++i) ledBase[i] = cfg::COLOR_MAT_BASE[i];
                out.println(F("# colour: that is NOT the plain mat (a cube or an edge under the sensor): using the mat's stored background"));
            }
        }
    }
    // Searching, but no background yet: a saturated reading, or none accepted for COLOR_BASE_WAIT_MS = something bright under the
    // sensor (a yellow cube right under it, 18 Dec). Then the mat's stored background, instead of waiting until the step times out.
    if (wantBase && !colourLive && ledBaseN < cfg::COLOR_BASE_READINGS) {
        if (baseWantMs == 0) baseWantMs = now;
        if (sat || now - baseWantMs >= cfg::COLOR_BASE_WAIT_MS) {
            for (uint8_t i = 0; i < 4; ++i) ledBase[i] = cfg::COLOR_MAT_BASE[i];
            ledBaseN = cfg::COLOR_BASE_READINGS;
            baseReading = true;
            out.println(sat ? F("# colour: SATURATED while measuring the background (a bright cube under the sensor): using the mat's stored background")
                            : F("# colour: no background in time: using the mat's stored background"));
        }
    }
    const bool baseReady = ledBaseN >= cfg::COLOR_BASE_READINGS;
    const colorid::MixResult r = colorid::classifyMix(colourRefs, d, ledBase);
    colour = (sat || !baseReady || !trusted) ? colorid::Colour::None : r.colour;
    out.print(F("C,"));
    out.print(now);
    for (uint8_t i = 0; i < 4; ++i) {
        out.print(',');
        out.print(d[i], 0);
    }
    for (uint8_t i = 0; i < 3; ++i) {
        out.print(',');
        out.print(d[3] > 0.0f ? d[i] / d[3] : 0.0f, 2);
    }
    out.print(',');
    if (sat)             out.print(F("SATURATED"));
    else if (!baseReady || baseReading) out.print(F("BACKGROUND"));
    else if (!trusted)   out.print(F("UNSURE"));
    else                 out.print(colourName(colour));
    out.print(',');
    out.print(colourName(r.best));
    out.print(',');
    out.print(r.err, 3);
    out.print(',');
    out.print(r.next, 3);
    out.print(',');
    out.print(r.cubeC, 0);
    out.print(',');
    out.print(r.share, 2);
    out.print(',');
    out.print(armPos());
    out.print(',');
    out.print(on[3]);
    out.print(',');
    out.println(off[3]);
    ledCubeC = colour != colorid::Colour::None ? r.cubeC : 0.0f;
    return true;
}

void printColourHeader() {
    out.println(F("# C,t,R,G,B,clear (LEDs on minus off),r,g,b,colour,best fit,its error,next error,cube clear,"
                  "background share,arm pulses,clear on,clear off"));
}

// Every loop: the engine runs while the pick looks for the cube, or C live is on.
void updateColour(uint32_t now) {
    const bool want = colourOk && (colourLive || picker.wantsColour() || side.active() || closeArm());
    if (want && !ledEngine) ledEngineStart(now);
    if (!want && ledEngine) ledEngineStop();
    if (!ledEngine) return;
    colorid::Colour c = colorid::Colour::None;
    if (!ledEngineStep(now, c)) return;
    if (picker.wantsColour()) picker.colour(c, now);
    if (side.active()) {
        if (ledCubeC > side.strongest()) sideColour = c;
        side.reading(ledCubeC, alignX());
    }
}

// ---------- Pick a cube (0 now, P after each cube line-up, src/core/pick.h) ----------
bool        pickFollow      = false;   // this pick began after a cube stop: follow the line on after it
uint8_t     extraIdx        = cfg::PICK_EXTRA_DEFAULT;

long extraPulses() {   // cfg::PICK_EXTRA_CM in arm encoder pulses (measured: cfg::ARM_PULSES_PER_CM)
    return static_cast<long>(cfg::PICK_EXTRA_CM[extraIdx] * cfg::ARM_PULSES_PER_CM + 0.5f);
}

void printExtra() {   // "3.0 cm (168 pulses)"
    out.print(cfg::PICK_EXTRA_CM[extraIdx], 1);
    out.print(F(" cm ("));
    out.print(extraPulses());
    out.print(F(" pulses)"));
}
uint32_t    pickStartMs     = 0;
uint32_t    lastPickMs      = 0;
uint32_t    lastPickPrintMs = 0;
pick::Phase lastPickPhase   = pick::Phase::Idle;
long        closeAt         = 0;       // arm position when the jaws closed
int16_t     armPwmNow       = 0;       // ramped arm PWM (soft start)
bool        reachYawActive  = false;   // IMU orientation snapshotted when arm extension starts
float       reachHeading    = 0.0f;    // IMU heading at start of REACH (deg)
bool        yawNudging      = false;   // true while firing a short gentle yaw correction pulse
uint32_t    yawTimerMs      = 0;       // end of current pulse, or end of settle pause

pick::Params pickParams() {
    pick::Params p;
    p.reachPwm    = cfg::PICK_REACH_PWM;
    p.inPwm       = cfg::ARM_IN_PWM;
    p.inPulses    = cfg::ARM_IN_STOP_PULSES + cfg::PICK_LIMIT_MARGIN;   // stops before loop()'s IN cut
    p.gripPwm     = cfg::HW_GRIP_PWM;
    p.closeMs     = cfg::GRIP_ON_CUBE_MS;
    p.maxPulses   = cfg::ARM_OUT_MAX_PULSES - cfg::ARM_STOP_EARLY_PULSES - cfg::PICK_LIMIT_MARGIN;
    p.extraPulses = extraPulses();
    p.lookFromPulses = cfg::PICK_LOOK_FROM_PULSES;
    p.stuckMs     = cfg::PICK_STUCK_MS;
    p.confirmMs   = cfg::PICK_CONFIRM_MS;
    p.phaseMaxMs  = cfg::PICK_PHASE_MAX_MS;
    p.fastPwm     = cfg::ARM_FAST_PWM;
    p.slowPulses  = cfg::ARM_SLOW_PULSES;
    return p;
}

const __FlashStringHelper* pickPhaseName(pick::Phase ph) {
    switch (ph) {
        case pick::Phase::Prep:    return F("PREP");
        case pick::Phase::Reach:   return F("REACH");
        case pick::Phase::Confirm: return F("CONFIRM");
        case pick::Phase::Extra:   return F("EXTRA");
        case pick::Phase::Close:   return F("CLOSE");
        case pick::Phase::Retract: return F("RETRACT");
        case pick::Phase::Done:    return F("DONE");
        case pick::Phase::Failed:  return F("FAILED");
        case pick::Phase::Idle:    break;
    }
    return F("IDLE");
}

const __FlashStringHelper* pickWhy(pick::Why w) {
    switch (w) {
        case pick::Why::NoCube:  return F("no cube colour seen all the way out (cube farther away, or not in front of the sensor?)");
        case pick::Why::Stuck:   return F("the arm stopped moving (blocked? battery off?)");
        case pick::Why::Timeout: return F("a step took too long");
        case pick::Why::Stopped: return F("stopped by a key");
        case pick::Why::None:    break;
    }
    return F("-");
}

void printPickLine(uint32_t now, const pick::Out& o) {
    out.print(F("P,"));
    out.print(now);
    out.print(',');
    out.print(pickPhaseName(picker.phase()));
    out.print(',');
    out.print(picker.arm());
    out.print(',');
    out.print(o.arm);
    out.print(',');
    out.println(o.grip);
}

void armOff() {
    armPwmNow = 0;
    pwm[2] = 0;
    motorArm.setMotorPwm(0);
}

void reachYawStop() {
    if (yawNudging || pwm[0] || pwm[1]) {
        pwm[0] = pwm[1] = 0;
        motorLeft.setMotorPwm(0);
        motorRight.setMotorPwm(0);
    }
    yawNudging = false;
}

// Gentle immediate IMU orientation correction while the arm is extending (REACH / EXTRA).
// Uses short micro-pulses with a settle pause so it corrects Z-twist without swaying left/right.
void updateReachYaw(uint32_t now, pick::Phase ph) {
    if (!cfg::PICK_YAW_HOLD) return;   // the wheels stay off while the arm works
    if (ph == pick::Phase::Reach && !reachYawActive) {
        reachHeading   = headingDeg;
        reachYawActive = gyroFresh(now);
        yawNudging     = false;
        yawTimerMs     = now;
    }
    const bool extending = (ph == pick::Phase::Reach || ph == pick::Phase::Extra);
    if (!reachYawActive || !extending) {
        reachYawStop();
        return;
    }
    if (!gyroFresh(now)) {
        reachYawStop();
        reachYawActive = false;
        return;
    }
    if (yawNudging) {
        if (static_cast<int32_t>(now - yawTimerMs) >= 0) {
            reachYawStop();
            yawTimerMs = now + cfg::PICK_YAW_SETTLE_MS;
        }
        return;
    }
    if (static_cast<int32_t>(now - yawTimerMs) < 0) return;
    const float err = reachHeading - headingDeg;   // + = twisted right, nudge left (-L, +R)
    if (err >= cfg::PICK_YAW_TRIGGER_DEG || err <= -cfg::PICK_YAW_TRIGGER_DEG) {
        const int16_t dir = err > 0.0f ? 1 : -1;
        pwm[0] = static_cast<int16_t>(-dir * cfg::PICK_YAW_NUDGE_PWM) * wheelSign[0];
        pwm[1] = static_cast<int16_t>( dir * cfg::PICK_YAW_NUDGE_PWM) * wheelSign[1];
        motorLeft.setMotorPwm(pwm[0]);
        motorRight.setMotorPwm(pwm[1]);
        yawNudging = true;
        yawTimerMs = now + cfg::PICK_YAW_NUDGE_MS;
    }
}

bool startPick(uint32_t now, bool follow, bool atCube) {   // atCube: after a cube stop, cubeDist is this cube's
    if (!colourOk) colourOk = colourInit();
    if (!colourOk) {
        out.println(F("# pick: NOT started, the colour sensor does not answer (it is what finds the cube)"));
        return false;
    }
    stopAll(now, F("pick starts"));
    if (!atCube) closeEnd();
    const bool armOut = pickArmOut;   // after a side search: jaws open, arm just short of the cube, background known
    pickArmOut = false;
    const long target = armOut ? grabAt : 0;
    grabAt = 0;
    pick::Params pp = pickParams();
    // The ultrasonic has just heard the cube: up to here there is none, so the jaws open while the arm goes out.
    if (atCube && !armOut) pp.clearPulses = static_cast<long>((cubeDist - cfg::SIDE_TIPS_SHORT_CM + cfg::SIDE_SENSOR_AHEAD_OF_TIPS_CM
                                                              - cfg::SIDE_SENSOR_AHEAD_OF_US_CM) * cfg::ARM_PULSES_PER_CM);
    if (pp.clearPulses > pp.maxPulses) pp.clearPulses = pp.maxPulses;
    if (armOut) pp.confirmMs = 0;      // it has just been seen: no second wait
    picker.setParams(pp);
    gripCount();   // the count up to now
    if (target > 0) picker.grab(armPos(), now, target, sideColour);
    else            picker.start(armPos(), now, static_cast<uint16_t>(gripShutMs), armOut);
    pickFollow      = follow;
    pickStartMs     = now;
    lastPickMs      = now;
    lastPickPrintMs = now;
    lastPickPhase   = target > 0 ? pick::Phase::Reach : picker.phase();   // so that its EXTRA is reported
    if (!armOut) ledBaseReset();
    closeAt         = 0;
    armPwmNow       = 0;
    reachYawActive  = false;
    reachYawStop();
    if (holding) out.println(F("# (the jaws open first: the cube they hold drops)"));
    holding = false;
    if (target > 0) return true;   // updatePick() says where it goes
    out.print(F("# pick: "));
    printJaws();
    out.println(gripShutMs > 0 ? F(": opening them by that much") : F(": not opening them"));
    out.print(F("# pick: arm IN (if out, stopping short of its inner end) + jaws OPEN, then arm OUT at PWM "));
    out.print(cfg::PICK_REACH_PWM);
    out.print(F(" until the colour sensor sees a cube, "));
    printExtra();
    out.print(F(" more (X changes it), jaws CLOSE, arm IN"));
    out.println(follow ? F(", then line following again. s or space stops") : F(". s or space stops"));
    out.println(F("# P,t,phase,arm pulses from its inner end,arm PWM (+ = out),jaws PWM (+ = close)"));
    printColourHeader();
    return true;
}

void cancelPick(const __FlashStringHelper* why) {   // a pick, a place or the arm coming in
    closeEnd();
    if (armHoming) {
        armHoming = false;
        armOff();
    }
    if (placer.active()) {
        placer.stop();
        armOff();
        reachYawActive = false;
        reachYawStop();
        gripRun(0);
        out.print(F("# place stopped ("));
        out.print(why);
        out.print(F("), arm left at "));
        out.print(armPos());
        out.println(F(" pulses: e brings it in"));
        return;
    }
    pickArmOut = false;
    if (side.active()) {
        side.stop();
        sideBroke = true;
        if (autoTest.active()) sendEvent(F("WHY"), why);
        armOff();
        gripRun(0);
        stopSpeedCtl();
        pwm[0] = pwm[1] = 0;
        applyPwm();
        out.print(F("# side search stopped ("));
        out.print(why);
        out.println(F("): e brings the arm in"));
        return;
    }
    if (!picker.active()) return;
    picker.stop();
    armOff();
    reachYawActive = false;
    reachYawStop();
    gripRun(0);
    out.print(F("# pick stopped ("));
    out.print(why);
    out.print(F("), arm left at "));
    out.print(armPos());
    out.println(F(" pulses: e brings it in (it stops before the inner end)"));
}

void endPick(uint32_t now) {
    armOff();
    reachYawActive = false;
    reachYawStop();
    gripRun(0);
    const float s = (now - pickStartMs) / 1000.0f;
    if (picker.phase() == pick::Phase::Done) {
        holding = true;
        out.print(F("# PICKED a "));
        out.print(colourName(picker.seen()));
        out.print(F(" cube in "));
        out.print(s, 1);
        out.print(F(" s: seen at "));
        out.print(picker.seenAt());
        out.print(F(" pulses out, jaws closed at "));
        out.print(closeAt);
        out.print(F(", arm back in ("));
        out.print(picker.endAt());
        out.println(F(" pulses from its inner end)"));
        if (picker.inShort()) {
            out.println(F("# (the arm stopped coming in early: does the cube hit the body?)"));
        }
        if (pickFollow) {
            out.println(F("# following the line again (it goes past other cubes while it holds one)"));
            startFollow(now);
        } else {
            out.println(F("# g follows the line"));
        }
        return;
    }
    out.print(F("# pick FAILED after "));
    out.print(s, 1);
    out.print(F(" s: "));
    out.print(pickWhy(picker.why()));
    out.print(F(". Arm at "));
    out.print(picker.endAt());
    out.print(F(" pulses"));
    out.println(F(". g follows on, 0 tries again"));
    if (picker.gripped()) {   // nothing can tell: go on as if they hold one
        holding = true;
        out.println(F("# the jaws closed blind: taken as HOLDING a cube"));
    }
}

// The arm for a pick or a place: + = OUT, soft start (cfg::PICK_ARM_RAMP_PWM), stops at once.
void armDrive(int16_t arm) {
    const int16_t armTarget = arm * cfg::ARM_OUT_SIGN;
    if (armTarget == 0 || (armPwmNow < 0 && armTarget > 0) || (armPwmNow > 0 && armTarget < 0)) {
        armPwmNow = 0;
    }
    if (armPwmNow < armTarget) {
        armPwmNow += cfg::PICK_ARM_RAMP_PWM;
        if (armPwmNow > armTarget) armPwmNow = armTarget;
    } else if (armPwmNow > armTarget) {
        armPwmNow -= cfg::PICK_ARM_RAMP_PWM;
        if (armPwmNow < armTarget) armPwmNow = armTarget;
    }
    pwm[2] = armPwmNow;
    motorArm.setMotorPwm(pwm[2]);
}

void updatePick(uint32_t now) {
    if (!picker.active()) return;
    if (now - lastPickMs < cfg::PICK_PERIOD_MS) return;
    lastPickMs = now;
    const pick::Out o = picker.update(armPos(), now);
    armDrive(o.arm);
    const int16_t g = o.grip * cfg::GRIP_CLOSE_SIGN;
    if (g != gripPwmNow) gripRun(g);
    const pick::Phase ph = picker.phase();
    updateReachYaw(now, ph);
    if (ph != lastPickPhase) {
        switch (ph) {
            case pick::Phase::Reach:
                out.println(F("# pick: arm in, jaws open: reaching OUT, looking for a cube colour"));
                break;
            case pick::Phase::Confirm:
                out.print(F("# pick: saw "));
                out.print(colourName(picker.first()));
                out.print(F(" at "));
                out.print(picker.arm());
                out.println(F(" pulses: arm stopped, looking again"));
                sendPick(F("SAW"), picker.first());
                break;
            case pick::Phase::Extra:
                out.print(F("# pick: "));
                out.print(colourName(picker.seen()));
                out.print(picker.unsure() ? F(" cube LOST on the second look, going by the first sight at ")
                                          : F(" cube confirmed at "));
                out.print(picker.seenAt());
                out.print(F(" pulses: going on to "));
                out.print(picker.target());
                out.println(picker.capped() ? F(" (cut at the OUT limit: the jaws will end SHORT of the cube; "
                                                "it is too far out for the arm)")
                                            : F(""));
                sendPick(picker.unsure() ? F("LOST") : F("SURE"), picker.seen());
                break;
            case pick::Phase::Close:
                closeAt = picker.arm();
                if (picker.why() != pick::Why::None) {
                    out.print(F("# pick: "));
                    out.print(pickWhy(picker.why()));
                    out.println(F(". Closing the jaws all the same, they may be round it"));
                    sendPick(picker.why() == pick::Why::NoCube ? F("NONE") : F("STUCK"), colorid::Colour::None);
                }
                out.print(F("# pick: closing the jaws at "));
                out.print(closeAt);
                out.println(picker.extraShort() ? F(" pulses (the arm stopped short of its target: blocked?)")
                                                : F(" pulses"));
                sendPick(F("CLOSE"), picker.seen());
                break;
            case pick::Phase::Retract:
                {
                    // The jaws stopped on the cube and squeezed it: count them where they touch it.
                    if (gripShutMs > cfg::GRIP_TOUCH_CUBE_MS) gripShutMs = cfg::GRIP_TOUCH_CUBE_MS;
                    out.println(F("# pick: jaws closed, arm IN"));
                }
                break;
            default:
                break;
        }
    }
    if (!picker.active()) {
        printPickLine(now, o);
        lastPickPhase = ph;
        endPick(now);
        closeAfterPick(now);
        return;
    }
    if (ph != lastPickPhase || now - lastPickPrintMs >= cfg::PICK_REPORT_MS) {
        lastPickPrintMs = now;
        printPickLine(now, o);
    }
    lastPickPhase = ph;
}

// ---------- Side search: the colour sensor finds where the cube really is (src/core/side_search.h) ----------
uint32_t          lastSideMs = 0;
sidesearch::Phase lastSidePhase = sidesearch::Phase::Idle;

bool startSide(uint32_t now) {   // cubeX, cubeDist, lineDir: from the ultrasonic
    if (!colourOk) colourOk = colourInit();
    if (!colourOk || !gyroSoon(now)) {
        out.println(F("# side search skipped: it needs the colour sensor and the gyro"));
        return false;
    }
    const float x = cubeX + cfg::GRIP_BEHIND_US_CM;   // here the jaws are level with the place the ultrasonic gave
    const float outCm = cubeDist + cfg::SIDE_SENSOR_AHEAD_OF_TIPS_CM - cfg::SIDE_SENSOR_AHEAD_OF_US_CM;
    sidesearch::Params p;
    p.farX      = x + sidesearch::farAhead(cubeDist, cfg::DEPOSIT_NEAR_US_CM, cfg::DEPOSIT_FAR_US_CM,
                                           cfg::SIDE_AHEAD_NEAR_CM, cfg::SIDE_AHEAD_FAR_CM);
    p.moreCm    = cfg::SIDE_MORE_CM;
    p.rise      = cfg::SIDE_RISE;
    p.flatFrom  = cfg::SIDE_FLAT_FROM;
    p.slowCm    = cfg::SIDE_SLOW_CM;
    p.nearX     = x - cfg::SIDE_BEHIND_CM;
    p.armPulses    = static_cast<long>((outCm - cfg::SIDE_TIPS_SHORT_CM) * cfg::ARM_PULSES_PER_CM);
    p.closerPulses = static_cast<long>((outCm - cfg::SIDE_TIPS_SHORT_2_CM) * cfg::ARM_PULSES_PER_CM);
    const long most = cfg::ARM_OUT_MAX_PULSES - cfg::ARM_STOP_EARLY_PULSES - 2 * cfg::PICK_LIMIT_MARGIN;
    const long least = cfg::ARM_IN_STOP_PULSES;
    if (p.armPulses > most)  p.armPulses = most;
    if (p.closerPulses > most) p.closerPulses = most;
    if (p.armPulses < least) p.armPulses = least;
    p.baseFrom = p.armPulses < cfg::PICK_LOOK_FROM_PULSES ? p.armPulses : cfg::PICK_LOOK_FROM_PULSES;
    p.baseFirst = true;   // background before the wheels move: the colour sensor is still short of the cube (18 Dec)
    gripCount();
    p.openMs  = static_cast<uint16_t>(gripShutMs);
    p.phaseMaxMs = cfg::PICK_PHASE_MAX_MS;
    p.goPwm   = cfg::SIDE_GO_PWM;
    p.backPwm = cfg::SIDE_BACK_PWM;
    p.armPwm  = cfg::PICK_REACH_PWM;
    p.armFastPwm    = cfg::ARM_FAST_PWM;
    p.armSlowPulses = cfg::ARM_SLOW_PULSES;
    p.gripPwm = cfg::HW_GRIP_PWM;
    if (!closeBaseKept) ledBaseReset();   // a close cube: measured before the turn, far from the cube
    closeBaseKept = false;
    armPwmNow = 0;
    holding   = false;
    grabAt    = 0;
    sideColour = colorid::Colour::None;
    sideBroke = false;
    side.start(p, now);
    lastSideMs    = now;
    lastSidePhase = side.phase();
    out.print(F("# side search: cube heard at x = "));
    out.print(cubeX, 1);
    out.print(F(", "));
    out.print(cubeDist, 1);
    out.print(F(" cm away. Arm out to "));
    out.print(p.armPulses);
    out.println(F(" pulses, on to the far end, then slowly back. s or space stops"));
    return true;
}

void updateSide(uint32_t now) {
    if (!side.active() || now - lastSideMs < cfg::PICK_PERIOD_MS) return;
    lastSideMs = now;
    // The IMU drops out now and then for ~0.25 s and comes back by itself (17 Dec: 3 searches ended at the first failed
    // read). Meanwhile the arm and the jaws go on and the wheels drive without steering; only a long loss ends the search.
    const bool gyroOk = gyroFresh(now);
    if (!gyroOk && now - lastImuMs > cfg::GYRO_LOST_MS) return cancelPick(F("the gyro does not answer"));
    const sidesearch::Out o = side.update(alignX(), armPos(), ledBaseN >= cfg::COLOR_BASE_READINGS, now);
    armDrive(o.arm);
    const int16_t g = o.grip * cfg::GRIP_CLOSE_SIGN;
    if (g != gripPwmNow) gripRun(g);
    if (o.wheels != 0) {
        const float ref = lineDirGyro ? sideDir : headingDeg;
        float c = gyroOk ? cfg::SIDE_HEADING_KP * (ref - headingDeg) : 0.0f;   // + = has to turn left
        if (c >  cfg::SIDE_HEADING_LIMIT) c =  cfg::SIDE_HEADING_LIMIT;
        if (c < -cfg::SIDE_HEADING_LIMIT) c = -cfg::SIDE_HEADING_LIMIT;
        const int16_t d = static_cast<int16_t>(c);
        driveWheels(o.wheels - d, o.wheels + d, now);
    } else if (ctlActive || pwm[0] || pwm[1]) {
        stopSpeedCtl();
        pwm[0] = pwm[1] = 0;
        applyPwm();
    }
    const sidesearch::Phase ph = side.phase();
    if (ph == lastSidePhase) return;
    const bool lookedBack = lastSidePhase == sidesearch::Phase::Back;
    lastSidePhase = ph;
    if (ph == sidesearch::Phase::Back) out.println(F("# side search: slowly back"));
    if (ph == sidesearch::Phase::Closer) out.println(F("# side search: nothing seen, so nearly straight: arm closer, slowly forward"));
    if (ph == sidesearch::Phase::Forth && lookedBack) out.println(F("# side search: falling from the start, so the cube is farther ahead: forward"));
    if (side.active()) return;
    if (ph == sidesearch::Phase::Failed) {
        out.println(F("# side search FAILED: a step took too long (arm, wheels or colour sensor). e brings the arm in"));
        sendEvent(F("WHY"), F("side search: a step took too long"));
        sideBroke = true;
        return;
    }
    const float heard = cubeX + cfg::GRIP_BEHIND_US_CM;
    float target = heard;
    if (ph == sidesearch::Phase::Done) {
        target = side.centre();
        // From the ultrasonic. Turned at a close cube: driving along does not change how far away it is, but the cube was not
        // where the scan put it. That error lies along the LINE, which is turned by closeTurnDeg from the new heading: found
        // `off` cm ahead along the heading = off x tan(turn) farther along the arm (18 Dec: found 5.7 cm ahead, the jaws closed
        // ~2 cm short and missed it; 0.4-2.8 cm behind gripped well).
        const float off  = target - heard;
        // Never shallower than straight out (distance heard + half a cube): a dive too deep does no harm, one too short misses
        // (AlHaitham, 18 Dec: a nearly straight cube found 4.2 cm along the line was taken as tilted, 0.8 cm shallower, and missed).
        const float straight = cubeDist + cfg::SIDE_HALF_CUBE_CM;
        float deep = closeOn() ? straight + off * tanf(closeTurnDeg * (3.14159265f / 180.0f))
                               : sidesearch::depth(cubeDist, cfg::SIDE_HALF_CUBE_CM, off);
        if (deep < straight) deep = straight;
        grabAt = static_cast<long>((deep - cfg::SIDE_GRAB_SHORT_CM + cfg::SIDE_SENSOR_AHEAD_OF_JAWS_CM
                                    - cfg::SIDE_SENSOR_AHEAD_OF_US_CM) * cfg::ARM_PULSES_PER_CM);
        out.print(F("# side search: cube's middle is "));
        out.print(target < heard ? heard - target : target - heard, 1);
        out.print(target < heard ? F(" cm BEFORE") : F(" cm AFTER"));
        out.print(F(" where the ultrasonic heard it ("));
        out.print(side.readings());
        out.print(F(" readings, strongest "));
        out.print(side.strongest(), 0);
        out.print(F("), "));
        out.print(side.peakAfter(), 1);
        out.print(F(" cm after the start of look "));
        out.print(side.looks());
        out.println(F(". Going there, then the pick"));
        sendSide(target - heard);
    } else {
        out.println(F("# side search: no cube colour. Lining up where the ultrasonic heard it, then the pick"));
        sendEvent(F("WHY"), F("side search: no colour seen. Normal pick"));
    }
    cubeX      = target - cfg::GRIP_BEHIND_US_CM;
    pickArmOut = true;
    if (ph == sidesearch::Phase::Done) {   // in front of the cube: the arm goes out now
        const float past = alignX() - target;
        lineUpOk = true;
        finishCube(now);
        if (past > cfg::SIDE_LINEUP_MIN_CM || past < -cfg::SIDE_LINEUP_MIN_CM) beginStep(now, Step::Nudge, target);
        return;
    }
    beginStep(now, Step::Check, target);
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);
}

// ---------- Close cube: back up, turn right at it, side search, pick, back onto the line (src/core/close_cube.h) ----------
// A cube heard nearer than cfg::CLOSE_CUBE_CM is level with the gripper: the side search's drive past it pushed it sideways.
closecube::Geometry closeGeometry() {
    closecube::Geometry g;
    g.usX  = cfg::US_AHEAD_OF_AXLE_CM;
    g.usY  = cfg::US_LEFT_OF_AXLE_CM;
    g.armX = cfg::GRIP_AHEAD_OF_AXLE_CM;
    // What sticks out farthest in the turn, with the arm out to the background place: a corner of the jaws (taken as
    // open), or the colour sensor.
    g.sweepR = closecube::sweepRadius(g.armX, g.usY, cfg::SIDE_SENSOR_AHEAD_OF_US_CM - cfg::SIDE_SENSOR_AHEAD_OF_TIPS_CM,
                                      cfg::SIDE_SENSOR_AHEAD_OF_US_CM, cfg::JAWS_HALF_OPEN_CM,
                                      cfg::CLOSE_BASE_PULSES / cfg::ARM_PULSES_PER_CM);
    g.clearCm    = cfg::CLOSE_CLEAR_CM;
    g.halfCube   = cfg::SIDE_HALF_CUBE_CM;
    g.maxBackCm  = cfg::CLOSE_MAX_BACK_CM;
    g.maxTurnDeg = cfg::CLOSE_MAX_TURN_DEG;
    return g;
}

float cubeAheadOfAxle() { return cfg::US_AHEAD_OF_AXLE_CM + cubeX - alignX(); }

void closeStart(uint32_t now, Step s, float target) {
    beginStep(now, s, target);
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);
}

// From where it is now: turn right until the arm points at the cube.
bool closeAim(uint32_t now) {
    const closecube::Aim a = closecube::aim(closeGeometry(), cubeAheadOfAxle(), cubeDist);
    if (!a.ok) {
        out.print(F("# close cube: cannot point the arm at it ("));
        out.print(a.turnDeg, 1);
        out.println(F(" deg): side search from here, along the line"));
        closeEnd();
        return startSide(now);   // (measures its own background)
    }
    closeTurnDeg = a.turnDeg;
    closeDist    = a.distCm;
    closePhase   = Close::Aim;
    closeBaseKept = ledBaseN >= cfg::COLOR_BASE_READINGS;
    closeStart(now, Step::Aim, lineDir - a.turnDeg);
    return true;
}

bool startClose(uint32_t now) {   // cubeX, cubeDist, lineDir: from the ultrasonic
    if (!colourOk) colourOk = colourInit();
    if (!colourOk || !lineDirGyro || !gyroSoon(now)) {
        out.println(F("# close cube: needs the colour sensor and the gyro, so as any other cube"));
        return false;
    }
    const float ahead = cubeAheadOfAxle();
    const closecube::Plan p = closecube::plan(closeGeometry(), ahead, cubeDist);
    out.print(F("# close cube: heard "));
    out.print(cubeDist, 1);
    out.print(F(" cm away, its middle "));
    out.print(cfg::US_AHEAD_OF_AXLE_CM - ahead, 1);
    out.print(F(" cm behind the ultrasonic. "));
    if (!p.ok) {
        out.print(F("Cannot: back "));
        out.print(p.backCm, 1);
        out.print(F(" cm, turn "));
        out.print(p.turn.turnDeg, 1);
        out.println(F(" deg. As any other cube"));
        return false;
    }
    closeFollow = !autoTest.active();
    out.print(p.backCm < 0.0f ? F("Forward ") : F("Back "));
    out.print(p.backCm < 0.0f ? -p.backCm : p.backCm, 1);
    out.print(F(" cm (arm out to measure the background), turn "));
    out.print(p.turn.turnDeg, 1);
    out.print(F(" deg right, side search along that heading ("));
    out.print(p.turn.distCm, 1);
    out.println(F(" cm away then), pick, back onto the line. s or space stops"));
    ledBaseReset();
    armPwmNow   = 0;
    closeBaseMs = now;
    if (p.backCm < cfg::ALIGN_TOLERANCE_CM && p.backCm > -cfg::ALIGN_TOLERANCE_CM) {
        closePhase = Close::Base;
        return true;
    }
    closePhase = Close::Retreat;
    closeStart(now, Step::Retreat, alignX() - p.backCm);
    return true;
}

// The background: arm out to the background place, the colour sensor away from the cube along the line.
bool closeWantsBase() {
    return armPos() >= cfg::PICK_LOOK_FROM_PULSES && cubeAheadOfAxle() - cfg::GRIP_AHEAD_OF_AXLE_CM >= cfg::CLOSE_BASE_CLEAR_CM;
}

// Every loop: while backing up and standing, the arm goes out to the background place; turn once it is measured.
bool closeArmOn = false;   // updateClose() drives the arm
void updateClose(uint32_t now) {
    if (!closeArm()) {
        if (closeArmOn) armOff();   // stopped (a key, STOP): the arm must not go on
        closeArmOn = false;
        return;
    }
    const long to = cfg::CLOSE_BASE_PULSES;
    armDrive(armPos() < to ? pick::armSpeed(to - armPos(), cfg::ARM_SLOW_PULSES, cfg::PICK_REACH_PWM, cfg::ARM_FAST_PWM) : 0);
    closeArmOn = true;
    if (closePhase != Close::Base) return;
    const bool based = ledBaseN >= cfg::COLOR_BASE_READINGS;
    if (!based && now - closeBaseMs < cfg::CLOSE_BASE_MAX_MS) return;
    if (armPos() < to - 10 && now - closeBaseMs < cfg::CLOSE_BASE_MAX_MS) return;
    armOff();
    closeArmOn = false;
    if (!based) out.println(F("# close cube: no background measured, the side search measures it"));
    closeAim(now);
}

// After the pick (or when there is nothing to pick): drive back to where it turned, then turn back to the line.
void closeBack(uint32_t now) {
    if (armPos() > cfg::AUTOTEST_ARM_IN_PULSES) {
        out.println(F("# close cube: the arm is still out, so the robot stays where it is (e brings the arm in)"));
        closeEnd();
        return;
    }
    out.println(F("# close cube: back to where it turned, then to the line's heading"));
    closePhase = Close::Undo;
    closeStart(now, Step::Undo, closeAimX);
}

void closeAfterPick(uint32_t now) {
    if (closePhase == Close::Picking) closeBack(now);
}

void closeStepEnded(uint32_t now, Step s, bool done, float toGo) {
    const float off = toGo < 0.0f ? -toGo : toGo;
    switch (s) {
        case Step::Retreat:
            if (!done && off > 1.0f) {
                armOff();
                out.print(F("# close cube: could not back up, "));
                out.print(off, 1);
                out.println(F(" cm to go. Stopped"));
                closeEnd();
                return;
            }
            closePhase  = Close::Base;   // updateClose() turns once the background is measured
            closeBaseMs = now;
            return;
        case Step::Aim:
            if (!done && off > 3.0f) {
                out.print(F("# close cube: the turn failed, "));
                out.print(off, 1);
                out.println(F(" deg to go. Turning back"));
                closePhase = Close::Unaim;
                closeStart(now, Step::Unaim, lineDir);
                return;
            }
            out.print(F("# close cube: turned "));
            out.print(lineDir - headingDeg, 1);
            out.print(F(" deg right, cube ~"));
            out.print(closeDist, 1);
            out.println(F(" cm away along the arm"));
            closeAimX  = alignX();
            cubeX      = alignX() - cfg::GRIP_BEHIND_US_CM;   // the jaws are level with it now
            cubeDist   = closeDist;
            sideDir    = lineDir - closeTurnDeg;
            closePhase = Close::Picking;
            if (!startSide(now)) closeBack(now);
            return;
        case Step::Undo:
            closePhase = Close::Unaim;
            closeStart(now, Step::Unaim, lineDir);
            return;
        case Step::Unaim:
            out.print(F("# close cube: back on the line's heading, "));
            out.print(headingDeg - lineDir, 1);
            out.println(done ? F(" deg off") : F(" deg off (turn FAILED)"));
            closeEnd();
            if (closeFollow) {
                closeFollow = false;
                startFollow(now);
            }
            return;
        default:
            return;
    }
}

// ---------- Place (H): arm out to the Habitat distance, let the cube go, arm in (src/core/place.h) ----------
uint32_t     placeStartMs = 0;
place::Phase lastPlacePhase = place::Phase::Idle;

const __FlashStringHelper* placePhaseName(place::Phase p) {
    switch (p) {
        case place::Phase::Out:     return F("OUT");
        case place::Phase::Settle:  return F("SETTLE");
        case place::Phase::Retract: return F("RETRACT");
        case place::Phase::Close:   return F("CLOSE");
        case place::Phase::Done:    return F("DONE");
        case place::Phase::Failed:  return F("FAILED");
        default:                    return F("IDLE");
    }
}

bool startPlace(uint32_t now) {
    gripCount();
    if (gripShutMs <= 0) {
        out.println(F("# place: NOT started, the jaws are counted OPEN, so they hold nothing (7 closes them)"));
        return false;
    }
    if (armPos() > cfg::PLACE_ARM_PULSES) {
        out.println(F("# place: NOT started, the arm is already farther out than the Habitat distance (e brings it in)"));
        return false;
    }
    stopAll(now, F("place starts"));
    // Jaws closed on a cube are at most this far closed, whatever the count says (at start-up it says
    // fully closed): opening by the count alone would push them past fully open.
    if (gripShutMs > cfg::GRIP_TOUCH_CUBE_MS) gripShutMs = cfg::GRIP_TOUCH_CUBE_MS;
    place::Params p;
    p.outPwm      = cfg::PICK_REACH_PWM;
    p.inPwm       = cfg::ARM_IN_PWM;
    p.gripPwm     = cfg::HW_GRIP_PWM;
    p.outPulses   = cfg::PLACE_ARM_PULSES;
    p.openPulses  = static_cast<long>(cfg::PLACE_OPEN_CM * cfg::ARM_PULSES_PER_CM);
    p.fastPwm     = cfg::ARM_FAST_PWM;
    p.slowPulses  = cfg::ARM_SLOW_PULSES;
    p.inPulses    = cfg::ARM_IN_STOP_PULSES + cfg::PICK_LIMIT_MARGIN;
    p.settleMs    = cfg::PLACE_SETTLE_MS;
    p.closeMs     = cfg::GRIP_TRAVEL_MS;   // after opening, the count is 0 = open
    p.stuckMs     = cfg::PICK_STUCK_MS;
    p.phaseMaxMs  = cfg::PICK_PHASE_MAX_MS;
    placer.setParams(p);
    placer.start(armPos(), now, static_cast<uint16_t>(gripShutMs));
    placeStartMs    = now;
    lastPickMs      = now;
    lastPickPrintMs = now;
    lastPlacePhase  = place::Phase::Idle;
    armPwmNow       = 0;
    reachYawActive  = false;
    reachYawStop();
    out.print(F("# place: arm OUT from "));
    out.print(armPos());
    out.print(F(" to "));
    out.print(cfg::PLACE_ARM_PULSES);
    out.print(F(" pulses, then arm IN, jaws OPEN for its first "));
    out.print(cfg::PLACE_OPEN_CM, 1);
    out.println(F(" cm, then CLOSE. s or space stops"));
    out.println(F("# D,t,phase,arm pulses from its inner end,arm PWM (+ = out),jaws PWM (+ = close)"));
    return true;
}

void endPlace(uint32_t now) {
    armOff();
    reachYawActive = false;
    reachYawStop();
    gripRun(0);
    if (placer.phase() == place::Phase::Done) {
        out.print(F("# PLACED in "));
        out.print((now - placeStartMs) / 1000.0f, 1);
        out.print(F(" s: jaws opened at "));
        out.print(placer.openAt());
        out.print(F(" pulses, arm back in at "));
        out.println(placer.endAt());
        return;
    }
    out.print(F("# place FAILED: the arm "));
    out.print(placer.why() == place::Why::Stuck ? F("got stuck") : F("took too long"));
    out.print(placer.released() ? F(" after letting the cube go") : F(" on the way out, the cube is still in the jaws"));
    out.print(F(". Arm at "));
    out.print(placer.endAt());
    out.println(F(" pulses"));
}

void updatePlace(uint32_t now) {
    if (!placer.active() || now - lastPickMs < cfg::PICK_PERIOD_MS) return;
    lastPickMs = now;
    const pick::Out    o  = placer.update(armPos(), now);
    const place::Phase ph = placer.phase();
    armDrive(o.arm);
    const int16_t g = o.grip * cfg::GRIP_CLOSE_SIGN;
    if (g != gripPwmNow) gripRun(g);
    if (placer.released()) holding = false;
    // Same small corrections against twisting as in the pick's reach.
    updateReachYaw(now, ph == place::Phase::Out ? pick::Phase::Reach : pick::Phase::Idle);
    if (ph != lastPlacePhase || now - lastPickPrintMs >= cfg::PICK_REPORT_MS) {
        lastPlacePhase  = ph;
        lastPickPrintMs = now;
        out.print(F("D,"));
        out.print(now);
        out.print(',');
        out.print(placePhaseName(ph));
        out.print(',');
        out.print(placer.arm());
        out.print(',');
        out.print(pwm[2] * cfg::ARM_OUT_SIGN);
        out.print(',');
        out.println(gripPwmNow * cfg::GRIP_CLOSE_SIGN);
    }
    if (!placer.active()) endPlace(now);
}

// ---------- HMI frames (docs/hmi_protocol.md): what the robot reports ----------
// Text from flash into a frame; a comma would split the field.
proto::Text& addF(proto::Text& t, const __FlashStringHelper* s) {
    const char* p = reinterpret_cast<const char*>(s);
    for (char c; (c = pgm_read_byte(p)) != 0; ++p) t.add(c == ',' ? ';' : c);
    return t;
}

void sendEvent(const __FlashStringHelper* name, const __FlashStringHelper* value) {
    proto::Text t;
    addF(t.add("EVT,"), name).add(',');
    addF(t, value);
    desk::frame(t.buf);
}

// What the ultrasonic found, for the HMI's log: without it a run over Bluetooth only says "no cube".
proto::Text& addCm(proto::Text& t, float cm) { return t.fixed(static_cast<uint32_t>(cm < 0.0f ? 0.0f : cm * 10.0f + 0.5f), 10, 1); }

// + = farther along the line than heard. Short: the longer text of 17 Dec (64 bytes as a frame) never reached the page.
void sendSide(float offCm) {
    proto::Text t;
    t.add("EVT,WHY,cube ");
    addCm(t, offCm < 0.0f ? -offCm : offCm);
    addF(t, offCm < 0.0f ? F(" cm behind") : F(" cm ahead"));
    addF(t, F("; look ")).add(static_cast<uint32_t>(side.looks()));
    addCm(addF(t, F(" peak after ")), side.peakAfter());
    desk::frame(t.buf);
}

void sendScanObject(const scan::Object& o) {   // EVT,OBJ,<kind>,<width>,<distance>,<echoes>,<x on the line or ->
    proto::Text t;
    addF(t.add("EVT,OBJ,"), kindName(o.kind)).add(',');
    addCm(t, o.width).add(',');
    addCm(t, o.dist).add(',').add(static_cast<uint32_t>(o.readings)).add(',');
    const float d = travelledCm();
    if (autoTest.active()) addCm(t, autoTest.cubeX(d, d - scanX0 - o.centre()));
    else                   t.add('-');
    desk::frame(t.buf);
}

void sendScanEnd() {   // EVT,SCAN,<pings>,<echoes>,<nearest echo cm, 0.0 = none>
    proto::Text t;
    t.add("EVT,SCAN,").add(static_cast<uint32_t>(usPings)).add(',').add(static_cast<uint32_t>(usEchoes)).add(',');
    addCm(t, usNearestCm);
    desk::frame(t.buf);
}

const __FlashStringHelper* resourceCode(colorid::Colour c) {   // W water, E energy, M materials
    switch (c) {
        case colorid::Colour::Blue:   return F("W");
        case colorid::Colour::Yellow: return F("E");
        case colorid::Colour::Red:    return F("M");
        case colorid::Colour::None:   break;
    }
    return F("-");
}

// EVT,PICK,<what>,<colour>,<arm pulses>: SAW, then SURE or LOST (second look), CLOSE; or NONE / STUCK.
void sendPick(const __FlashStringHelper* what, colorid::Colour c) {
    const long a = armPos();
    proto::Text t;
    addF(t.add("EVT,PICK,"), what).add(',');
    addF(t, resourceCode(c)).add(',').add(static_cast<uint32_t>(a < 0 ? 0 : a));
    desk::frame(t.buf);
}

// ---------- The whole auto-test (A): src/core/autotest.h says what comes next ----------
uint32_t autoStartMs = 0;
bool     resSeenSent = false;

const __FlashStringHelper* autoStepName(autotest::Step s) {
    using S = autotest::Step;
    switch (s) {
        case S::Join:   return F("JOIN the line");
        case S::Seek:   return F("SEEK the cube");
        case S::Pick:   return F("PICK");
        case S::Turn:   return F("TURN 180");
        case S::Return: return F("RETURN to Habitat");
        case S::Zone:   return F("ZONE, last cm");
        case S::Place:  return F("PLACE");
        case S::Done:   return F("DONE");
        case S::Failed: return F("FAILED");
        default:        return F("IDLE");
    }
}

const __FlashStringHelper* autoStepCode(autotest::Step s) {
    using S = autotest::Step;
    switch (s) {
        case S::Join:   return F("JOIN");
        case S::Seek:   return F("SEEK");
        case S::Pick:   return F("PICK");
        case S::Turn:   return F("TURN");
        case S::Return: return F("RETURN");
        case S::Zone:   return F("ZONE");
        case S::Place:  return F("PLACE");
        case S::Done:   return F("DONE");
        case S::Failed: return F("FAILED");
        default:        return F("IDLE");
    }
}

// "# AUTO 12.3 s: SEEK the cube, axle at x = 31.3". Short: the wheels may be turning.
void printAuto(uint32_t now) {
    out.print(F("# AUTO "));
    out.print((now - autoStartMs) / 1000.0f, 1);
    out.print(F(" s: "));
    out.print(autoStepName(autoTest.step()));
    out.print(F(", axle at x = "));
    out.println(autoTest.x(travelledCm()), 1);
    sendEvent(F("STEP"), autoStepCode(autoTest.step()));
}

// Every motor off, whatever is going on.
void stopEverything(uint32_t now, const __FlashStringHelper* why) {
    autoTest.fail();
    cancelTurn();
    if (follower.active()) stopFollow(now);
    endStep(now, why);
    cancelPick(why);
    gripStop();
    stopAll(now, why);
}

void autoFail(uint32_t now, const __FlashStringHelper* why) {
    stopEverything(now, why);
    autoTest.fail();
    printAuto(now);
    out.print(F("# AUTO-TEST FAILED: "));
    out.println(why);
    sendEvent(F("AUTOTEST_FAILED"), why);
}

mission::Mission hmi;   // READY / RUNNING / WAIT_RESUME...: the HMI starts and stops the run through it

// Why the auto-test cannot start now (nullptr: it can).
const __FlashStringHelper* autoProblem(uint32_t now) {
    if (!colourOk) colourOk = colourInit();
    if (hmi.state() == mission::State::Estop || hmi.state() == mission::State::WaitResume ||
        hmi.state() == mission::State::Recovery)      return F("stopped by the HMI: RESUME first");
    if (autoTest.active())                            return F("already running");
    if (armBusy())                                    return F("the arm is moving");
    if (running || gripPwmNow != 0)                    return F("the arm or gripper is still moving");
    if (biasLeft > 0)                                 return F("gyro still calibrating (2 s)");
    if (!gyroFresh(now))                              return F("gyro not ready: keep still and calibrate (c)");
    if (!colourOk)                                    return F("the colour sensor does not answer");
    if (cfg::US_PORT == 0)                            return F("no ultrasonic");
    if (armPos() > 2 * cfg::ARM_IN_STOP_PULSES)       return F("the arm is out: bring it in first");
    gripCount();
    if (gripShutMs < cfg::GRIP_TOUCH_CUBE_MS)         return F("the jaws are open (in the ultrasonic's way): close them");
    return nullptr;
}

// By key or by the HMI, after autoProblem() has agreed.
void startAuto(uint32_t now) {
    stopEverything(now, F("auto-test starts"));
    scanOn = alignOn = straightenOn = pickOn = true;     // the keys may have switched them off
    speedPwm = cfg::AUTOTEST_PWM;
    steerIdx = cfg::FOLLOW_STEER_DEFAULT;
    runIdx   = cfg::FOLLOW_RUN_DEFAULT;
    holding  = false;
    resSeenSent = false;
    autoStartMs = now;
    out.print(F("# AUTO-TEST: facing the line, axle at x = "));
    out.print(cfg::AUTOTEST_START_X_CM, 2);
    out.print(F(": line, cube, turn, Habitat. s or space STOPS"));
    desk::endReply(now);
    startJoin(now, linefollow::LineJoin::Way::Spot);
    autoTest.start(travelledCm());
    printAuto(now);
}

// The jaws are ~level with Habitat: the last cm, forward or backward.
void startZone(uint32_t now) {
    if (follower.active()) stopFollow(now, F("near Habitat"));
    autoTest.zoneMove();
    printAuto(now);
    scanX0 = travelledCm();
    beginStep(now, Step::Zone, autoTest.toZone(travelledCm()));
    printStepLine(now, stepPos(), 0);
    if (!mover.active()) endStep(now, nullptr);
}

void updateAuto(uint32_t now) {
    using S = autotest::Step;
    if (!autoTest.active()) return;
    const float d = travelledCm();
    switch (autoTest.step()) {
        case S::Join:
            if (joiner.active()) return;
            if (joiner.state() != linefollow::LineJoin::State::Done) return autoFail(now, F("did not join the line"));
            autoTest.joined(d);   // updateJoin() has started the following
            break;
        case S::Seek:
            if (follower.active()) {
                if (autoTest.tooFar(d)) autoFail(now, F("no cube up to the end of the line"));
                return;
            }
            if (step == Step::None && !picker.active() && !side.active() && closePhase != Close::Base)
                return autoFail(now, F("line following ended before a cube"));
            autoTest.cubeFound();
            break;
        case S::Pick:
            if (picker.active() && picker.phase() == pick::Phase::Extra && !resSeenSent) {
                resSeenSent = true;
                sendEvent(F("RES_SEEN"), resourceCode(picker.seen()));
            }
            if (step != Step::None || picker.active() || side.active() || closePhase == Close::Base) return;
            resSeenSent = false;
            if (sideBroke) {
                sideBroke = false;
                return autoFail(now, F("the side search stopped early"));
            }
            if (armPos() > cfg::AUTOTEST_ARM_IN_PULSES) return autoFail(now, F("the arm is not back in"));
            autoTest.pickEnded(holding, d);
            if (autoTest.step() == S::Failed) return autoFail(now, F("no cube in the jaws"));
            if (autoTest.step() == S::Seek) {
                startFollow(now, true);   // true: without its long print. That took > LINE_GYRO_GAP_MS, the
                break;                    // gyro looked stale and the search stopped at once (16 Dec)
            }
            if (picker.seen() != colorid::Colour::Blue) out.println(F("# AUTO: that cube did not look BLUE, going on"));
            sendEvent(F("RES_TAKEN"), resourceCode(picker.seen()));
            sendEvent(F("TARGET"), F("HABITAT"));
            gyroRun       = gyroFresh(now);
            lastTurnState = linefollow::LineTurn::State::Idle;
            lineTurn.start(now, gyroRun, facingPickup == cfg::LINE_TURN_OVER_PICKUP);
            break;
        case S::Turn: {
            if (lineTurn.active()) return;
            const bool aligned = lineTurn.state() == linefollow::LineTurn::State::Aligned;
            if (!aligned && lineTurn.state() != linefollow::LineTurn::State::Missed)
                return autoFail(now, F("the 180-deg turn failed"));
            if (facingPickup) return autoFail(now, F("the 180-deg turn stopped half way"));
            autoTest.turned(d);
            if (aligned && autoTest.nearZone(d)) return startZone(now);
            startFollow(now, true, aligned, lineTurn.lineOnFarSide());   // missed the stripe: search for it
            break;
        }
        case S::Return:
            if (!follower.active()) return autoFail(now, F("lost the line on the way back"));
            if (follower.phase() == linefollow::Phase::Follow && autoTest.nearZone(d)) startZone(now);
            return;
        case S::Zone:
            if (step != Step::None) return;
            if (!lineUpOk) return autoFail(now, F("did not get level with Habitat"));
            autoTest.place();
            if (!startPlace(now)) return autoFail(now, F("the place did not start"));
            break;
        case S::Place:
            if (placer.active()) return;
            if (placer.phase() != place::Phase::Done) return autoFail(now, F("the place failed"));
            autoTest.placed();
            sendEvent(F("RES_DEPOSITED"), F("HABITAT"));
            printAuto(now);
            out.println(now - autoStartMs < cfg::AUTOTEST_LIMIT_MS ? F("# AUTO-TEST DONE, under 2 minutes. A runs it again from the start position")
                                                                  : F("# AUTO-TEST DONE, but over 2 minutes"));
            {
                proto::Text t;
                t.add("EVT,AUTOTEST_DONE,").fixed(now - autoStartMs, 1000, 1);
                desk::frame(t.buf);
            }
            return;
        default:
            return;
    }
    printAuto(now);
}

void printHelp() {
    out.println(F("# A the whole AUTO-TEST: start move T, find the cube, pick, turn, place in Habitat. s or space stops it"));
    out.print(F("# 1/q slot "));
    out.print(cfg::DRIVE_LEFT_SLOT);
    out.print(F(" (left wheel?) +/-, 2/w slot "));
    out.print(cfg::DRIVE_RIGHT_SLOT);
    out.print(F(" (right wheel?) +/-, 3/e slot "));
    out.print(cfg::ARM_SLOT);
    out.println(F(" arm OUT / IN (short pushes), 9 = the arm is fully IN now"));
    out.print(F("# 4 gripper CLOSE, 5 OPEN (short pushes), 7 CLOSE fully, 8 OPEN fully, on DC output "));
    out.print(cfg::DC_OUT_NAME[gripOut]);
    out.print(F(", J = the jaws are fully CLOSED now"));
    out.println(F(", 6 = try the next DC output (4A 4B 3A 2A 1A) with one + push"));
    out.println(F("# f forward, b backward, l spin left, r spin right (uses the wheel signs in config.h)"));
    out.println(F("# s or space STOP, a faster, d slower, z wheel encoders to 0, p status, v, h"));
    out.println(F("# u ultrasonic live, n line follower live, i IMU live, c IMU calibrate (keep still 2 s)"));
    out.println(F("# g line following (search, then follow the edge), G timed follow + 180-deg turn onto stripe"));
    out.println(F("# t run time 3/5/10/20 s, x steering 1 smooth/2 medium/3 strong"));
    out.print(F("# m speed "));
    for (uint8_t i = 0; i < cfg::FOLLOW_SPEED_CHOICES; ++i) {
        out.print(cfg::FOLLOW_SPEED_PWM[i]);
        out.print(F(" -> "));
    }
    out.print(cfg::FOLLOW_SPEED_PWM[0]);
    out.println(F(" (line following and f b l r; a / d step by 20)"));
    out.println(F("# k wheel speed control on/off (encoders make both wheels turn at the asked speed)"));
    out.println(F("# o cube scan on/off while line following (ultrasonic: stops at a cube)"));
    out.println(F("# j gripper line-up after a cube on/off (drives until the jaws are level with the cube)"));
    out.println(F("# y straighten after the line-up on/off (turns back to the line's direction, then checks)"));
    out.println(F("# P pick after the line-up on/off (arm out until the colour sensor sees the cube, a little more,"));
    out.println(F("#   jaws close, arm in, follow on), 0 pick NOW from here, X extra after seeing it 4.5/5.5/6.5/7.5 cm, C colour live"));
    out.print(F("# H place the held cube NOW, from here: arm out "));
    out.print(cfg::PLACE_ARM_PULSES);
    out.println(F(" pulses (Habitat), jaws open, arm in, jaws close"));
    out.println(F("# D start move: facing the line, ~15 cm before it: drive to it, right onto it, back up, then follow"));
    out.println(F("# T start move, other way: drive until the axle is on the line, turn right on the spot, then follow"));
    out.println(F("# F gripper faces the pick-up areas (G turns left) / our colony (G turns right); pick-up at start-up"));
    out.println(F("# E,t,pwm1,pwm2,pwm3,enc1,enc2,enc3,speed1,speed2,speed3   T,ran_ms,pulses1,pulses2,pulses3"));
}

void printStatus(uint32_t now) {
    out.print(F("# speed PWM "));
    out.print(speedPwm);
    out.print(F(", encoders "));
    for (uint8_t i = 0; i < N; ++i) {
        out.print(readPulses(i));
        out.print(i + 1 < N ? ',' : ' ');
    }
    if (cfg::US_PORT != 0) {
        out.print(F(", ultrasonic "));
        out.print(usCm(), 1);
        out.print(F(" cm"));
    }
    out.print(F(", arm "));
    out.print(armPos());
    out.print(F(" of "));
    out.print(cfg::ARM_OUT_MAX_PULSES);
    out.print(F(" pulses out"));
    out.print(colourOk ? F(", colour sensor OK, ") : F(", colour sensor NOT answering, "));
    out.print(!imuOk ? F("IMU NOT answering, ") : (calibrated ? F("gyro READY, ") : F("gyro uncalibrated (press c), ")));
    gripCount();
    printJaws();
    if (holding) out.print(F(", HOLDING a cube"));
    out.print(F(", line follow run "));
    out.print(cfg::FOLLOW_RUN_MS[runIdx] / 1000);
    out.print(F(" s, steering "));
    out.print(steerIdx + 1);
    out.println();
    printTrims();
    desk::endReply(now);
}

// The speed used by line following and f b l r, and what it means on the floor (with the speed
// control on, the wheels turn at the asked speed whatever the battery).
void printSpeed(uint32_t now) {
    const float cmPerS = speedPwm * cfg::SPEED_PPS_PER_PWM * cfg::DRIVE_CM_PER_PULSE;
    out.print(F("# speed PWM "));
    out.print(speedPwm);
    out.print(F(" of 255: about "));
    out.print(cmPerS, 0);
    out.print(F(" cm/s, a scan reading every "));
    out.print(cmPerS * cfg::SCAN_PERIOD_MS / 1000.0f, 1);
    out.print(F(" cm (scan and steering tuned at PWM "));
    out.print(cfg::FOLLOW_SPEED_PWM[0]);
    out.print(follower.active() ? F("). Line following keeps its speed until the next g")
                                : F("). Used by the next g / f b l r"));
    desk::endReply(now);
}

bool handle(char c, uint32_t now) {
    const int16_t p = speedPwm;
    // During the auto-test only STOP and the reports answer: a wrong key must not start something else.
    if (autoTest.active() && isalnum(c) && c != 's' && c != 'p' && c != 'v') {
        out.print(F("# AUTO-TEST running: s or space stops it"));
        desk::endReply(now);
        return true;
    }
    if (hmi.state() != mission::State::Ready && hmi.state() != mission::State::Running &&
        hmi.state() != mission::State::End && isalnum(c) && c != 's' && c != 'c' && c != 'p' && c != 'v' && c != 'h') {
        out.print(F("# STOPPED by the HMI: RESUME first (here: $RESUME,1)"));
        desk::endReply(now);
        return true;
    }
    switch (c) {
        case 'A':   // the whole auto-test
            if (const __FlashStringHelper* no = autoProblem(now)) {
                out.print(F("# AUTO-TEST not started: "));
                out.print(no);
                desk::endReply(now);
                return true;
            }
            hmi.newRun();                                             // the HMI sees a run started by key too
            hmi.onCommand(proto::parseCommand("START,0"));
            startAuto(now);
            return true;
        case 's':
        case ' ':
            if (autoTest.active()) out.println(F("# AUTO-TEST stopped"));
            stopEverything(now, F("STOP command"));
            if (hmi.state() == mission::State::Recovery) hmi.onCommand(proto::parseCommand("STOP"));   // the arm was coming in
            out.print(F("# all motors off"));
            desk::endReply(now);
            return true;
        case 'G':
        case 'g':
            if (follower.active() || lineTurn.active() || joiner.active()) {   // a held key repeats: don't restart
                out.print(F("# already line following / turning (s or space stops)"));
                desk::endReply(now);
            } else if (armBusy()) {   // the arm may be out: never drive off with it
                out.print(F("# picking or placing: wait for it to end, or s stops it (then e brings the arm in)"));
                desk::endReply(now);
            } else if (biasLeft > 0) {      // the heading is frozen while calibrating
                out.print(F("# wait: gyro still calibrating (2 s), then press g again"));
                desk::endReply(now);
            } else {
                turnRequested = (c == 'G');
                if (turnRequested) out.println(F("# G: timed follow, then 180-deg spin back onto stripe and stop"));
                endStep(now, F("line following starts"));
                startFollow(now);
            }
            return true;
        case 't':
            runIdx = (runIdx + 1) % cfg::FOLLOW_RUN_CHOICES;
            out.print(F("# line following run time "));
            out.print(cfg::FOLLOW_RUN_MS[runIdx] / 1000);
            out.print(F(" s"));
            desk::endReply(now);
            return true;
        case 'x':
            steerIdx = (steerIdx + 1) % cfg::FOLLOW_STEER_PRESETS;
            out.print(F("# steering "));
            out.print(steerIdx + 1);
            out.print(F(" of "));
            out.print(cfg::FOLLOW_STEER_PRESETS);
            out.print(F(": soft "));
            out.print(cfg::FOLLOW_SOFT_PWM[steerIdx]);
            out.print(F(", hard "));
            out.print(cfg::FOLLOW_HARD_PWM[steerIdx]);
            desk::endReply(now);
            return true;
        case '1': start( p, 0, 0, cfg::HW_RUN_MS, now); return true;
        case 'q': start(-p, 0, 0, cfg::HW_RUN_MS, now); return true;
        case '2': start(0,  p, 0, cfg::HW_RUN_MS, now); return true;
        case 'w': start(0, -p, 0, cfg::HW_RUN_MS, now); return true;
        case '3':   // OUT, never past the OUT limit
            if (armPos() >= cfg::ARM_OUT_MAX_PULSES - cfg::ARM_STOP_EARLY_PULSES) {
                out.print(F("# arm already at its OUT limit ("));
                out.print(armPos());
                out.print(F(" pulses): e brings it in"));
                desk::endReply(now);
            } else {
                start(0, 0, cfg::ARM_OUT_SIGN * cfg::HW_ARM_PWM, cfg::HW_NUDGE_MS, now);
            }
            return true;
        case '9':   // the arm is fully in now (by hand): nothing moves
            setArmZero(now);
            return true;
        case 'e':   // IN, a short push, from anywhere (Munad, 10 Dec): it is up to whoever presses it
            start(0, 0, -cfg::ARM_OUT_SIGN * cfg::ARM_IN_PWM, cfg::HW_NUDGE_MS, now);
            return true;
        case '4': gripPush( cfg::GRIP_CLOSE_SIGN * cfg::HW_GRIP_PWM, cfg::HW_GRIP_MS, now); return true;    // CLOSE a bit
        case '5':   // OPEN a bit (always: by hand, to correct the count if the jaws are not really open)
            holding = false;
            if (gripShutMs == 0) out.println(F("# (counted fully open already: only if they are NOT)"));
            gripPush(-cfg::GRIP_CLOSE_SIGN * cfg::HW_GRIP_PWM, cfg::HW_GRIP_MS, now);
            return true;
        case '7': gripFull(true, now); return true;   // CLOSE fully (what is left by the count)
        case '8':   // OPEN fully (only as far as they are closed, by the count)
            holding = false;
            gripFull(false, now);
            return true;
        case 'J':   // the jaws are fully closed now: nothing moves
            setJawsClosed(now);
            return true;
        case '6':   // which DC output is the gripper on? the next one, with a short + push to see
            gripStop();
            gripOut = (gripOut + 1) % cfg::DC_OUT_COUNT;
            out.print(F("# gripper keys now on DC output "));
            out.print(cfg::DC_OUT_NAME[gripOut]);
            out.println(F(" (if the jaws move now, tell me this name)"));
            gripPush(cfg::HW_GRIP_PWM, cfg::HW_GRIP_MS, now);
            return true;
        case 'f': start( p,  p, 0, cfg::HW_RUN_MS, now, true); return true;
        case 'b': start(-p, -p, 0, cfg::HW_RUN_MS, now, true); return true;
        case 'l': start(-p,  p, 0, cfg::HW_RUN_MS, now, true); return true;
        case 'r': start( p, -p, 0, cfg::HW_RUN_MS, now, true); return true;
        case 'k':
            speedCtl = !speedCtl;
            if (!speedCtl && ctlActive) {   // switched off while moving: plain PWM from now on
                ctlActive = false;
                driveWheels(request[0], request[1], now);
            }
            printTrims();
            desk::endReply(now);
            return true;
        case 'a':   // faster (letters, not [ ]: those need AltGr on a French keyboard)
        case 'd':   // slower
            if (c == 'a') speedPwm = (speedPwm > 255 - cfg::HW_PWM_STEP) ? 255 : speedPwm + cfg::HW_PWM_STEP;
            else speedPwm = (speedPwm < cfg::HW_PWM_MIN + cfg::HW_PWM_STEP) ? cfg::HW_PWM_MIN : speedPwm - cfg::HW_PWM_STEP;
            printSpeed(now);
            return true;
        case 'm': {   // the next slower speed of FOLLOW_SPEED_PWM, after the slowest back to the fastest
            uint8_t next = cfg::FOLLOW_SPEED_PWM[0];
            for (uint8_t i = 0; i < cfg::FOLLOW_SPEED_CHOICES; ++i) {
                if (cfg::FOLLOW_SPEED_PWM[i] < speedPwm) {
                    next = cfg::FOLLOW_SPEED_PWM[i];
                    break;
                }
            }
            speedPwm = next;
            printSpeed(now);
            return true;
        }
        case 'z':
            endStep(now, F("encoders set to 0"));   // its position is counted from the encoders
            noInterrupts();
            for (uint8_t i = 0; i < 2; ++i) motor[i]->setPulsePos(0);   // wheels only: the arm keeps its home
            interrupts();
            if (ctlActive) {                 // the controllers count from the new zero
                for (uint8_t i = 0; i < 2; ++i) wheelCtl[i].start(fwdPulses(i), now);
            }
            out.print(F("# wheel encoders set to 0 (the arm keeps its home)"));
            desk::endReply(now);
            return true;
        case 'u':
            usLive = (cfg::US_PORT != 0) && !usLive;
            if (cfg::US_PORT == 0) out.print(F("# ultrasonic not plugged in (US_PORT = 0 in config.h)"));
            else out.print(usLive ? F("# ultrasonic live ON") : F("# ultrasonic live OFF"));
            desk::endReply(now);
            return true;
        case 'o':
            scanOn = (cfg::US_PORT != 0) && !scanOn;
            if (cfg::US_PORT == 0) out.print(F("# ultrasonic not plugged in (US_PORT = 0 in config.h)"));
            else out.print(scanOn ? F("# cube scan ON (next g)") : F("# cube scan OFF (next g)"));
            desk::endReply(now);
            return true;
        case 'j':
            alignOn = !alignOn;
            out.print(alignOn ? F("# gripper line-up after a cube ON (jaws ")
                              : F("# gripper line-up after a cube OFF (stops where the scan decides) ("));
            out.print(cfg::GRIP_BEHIND_US_CM, 1);
            out.print(F(" cm behind the ultrasonic)"));
            desk::endReply(now);
            return true;
        case 'y':
            straightenOn = !straightenOn;
            out.print(straightenOn ? F("# straighten after the line-up ON (turns back to the line's direction, then checks)")
                                   : F("# straighten after the line-up OFF"));
            desk::endReply(now);
            return true;
        case '0':   // pick NOW, from where the robot stands (no line-up)
            if (armBusy()) {
                out.print(F("# already picking or placing (s or space stops)"));
                desk::endReply(now);
                return true;
            }
            cancelTurn();
            if (follower.active()) stopFollow(now);
            endStep(now, F("pick key"));
            out.print(F("# pick NOW, from here"));
            desk::endReply(now);
            startPick(now, false);
            return true;
        case 'D':   // start move: drive to the line, quarter circle onto it, back up, then follow it
        case 'T':   // the other start move: axle onto the line, turn on the spot, then follow it
            if (armBusy() || biasLeft > 0 || armPos() > 2 * cfg::ARM_IN_STOP_PULSES) {
                out.print(armBusy() ? F("# picking or placing: wait for it to end")
                          : biasLeft > 0 ? F("# wait: gyro still calibrating (2 s), then press it again")
                                         : F("# start move NOT started: the arm is out (e brings it in)"));
                desk::endReply(now);
                return true;
            }
            cancelTurn();
            if (follower.active()) stopFollow(now);
            endStep(now, F("start move key"));
            out.print(c == 'T' ? F("# START MOVE, turn on the spot") : F("# START MOVE"));
            desk::endReply(now);
            startJoin(now, c == 'T' ? linefollow::LineJoin::Way::Spot : linefollow::LineJoin::Way::Arc);
            return true;
        case 'F':   // tell it which side the gripper faces (G turns left or right by it)
            facingPickup = !facingPickup;
            out.print(facingPickup ? F("# gripper faces the PICK-UP areas: G turns ") : F("# gripper faces our COLONY: G turns "));
            out.print(facingPickup == cfg::LINE_TURN_OVER_PICKUP ? F("LEFT") : F("RIGHT"));
            desk::endReply(now);
            return true;
        case 'H':   // place the held cube NOW, from where the robot stands (Habitat arm distance)
            if (armBusy()) {
                out.print(F("# already picking or placing (s or space stops)"));
                desk::endReply(now);
                return true;
            }
            cancelTurn();
            if (follower.active()) stopFollow(now);
            endStep(now, F("place key"));
            out.print(F("# place NOW, from here"));
            desk::endReply(now);
            startPlace(now);
            return true;
        case 'P':
            pickOn = !pickOn;
            out.print(pickOn ? F("# pick after each cube line-up ON") : F("# pick after each cube line-up OFF"));
            desk::endReply(now);
            return true;
        case 'X':
            extraIdx = (extraIdx + 1) % cfg::PICK_EXTRA_CHOICES;
            out.print(F("# pick: after seeing the cube the arm goes "));
            printExtra();
            out.print(F(" more. Next pick"));
            desk::endReply(now);
            return true;
        case 'C':
            if (!colourOk) colourOk = colourInit();
            colourLive = colourOk && !colourLive;
            if (colourLive) {
                ledBaseReset();
                out.println(F("# colour live ON (LEDs on / off: one C line per measurement, 6 a second). The "
                              "first ~1 s is the background: keep the cube AWAY until a line says it is taken"));
                printColourHeader();
            }
            out.print(colourLive ? F("# C again stops") : F("# colour live OFF"));
            desk::endReply(now);
            return true;
        case 'n':
            lineLive = !lineLive;
            lastLine = 0xFF;   // print the current state at once
            out.print(lineLive ? F("# line follower live ON (port ") : F("# line follower live OFF (port "));
            out.print(cfg::LINE_PORT);
            out.print(')');
            desk::endReply(now);
            return true;
        case 'i':
            if (!imuOk) imuOk = imuInit();
            imuLive = imuOk && !imuLive;
            out.print(imuLive ? F("# IMU live ON") : F("# IMU live OFF"));
            desk::endReply(now);
            return true;
        case 'c':
            if (!imuOk) imuOk = imuInit();
            if (imuOk) {
                calibrated = false;
                biasLeft   = cfg::IMU_BIAS_SAMPLES;
                biasSum    = 0.0f;
                out.print(F("# IMU: calibrating, keep the robot STILL for 2 s"));
            } else {
                out.print(F("# IMU not found (colour sensor live is capital C)"));
            }
            desk::endReply(now);
            return true;
        case 'p':
            printStatus(now);
            return true;
        case 'v':
            out.print(F("# VER," CFG_FW_VERSION ",hw_robot," __DATE__ " " __TIME__));
            desk::endReply(now);
            return true;
        case 'h':
        case '?':
            printHelp();
            return true;
        default:
            return false;   // note: '+' is never a command (the Bluetooth module's "+ERROR01")
    }
}

// ---------- HMI link: frames in, states out (docs/hmi_protocol.md, tools/hmi/index.html) ----------
uint32_t        lastHmiMs     = 0;       // last valid frame over Bluetooth
bool            hmiLinked     = false;
mission::State  hmiPublished  = mission::State::Boot;
uint8_t         hmiGyro       = 0xFF;    // last reported: 0 not ready, 1 calibrating, 2 ready
uint32_t        lastHbMs      = 0;
uint32_t        hmiEndMs      = 0;
uint32_t        hmiStillMs    = 0;       // after a STOP: since when no encoder has moved
long            hmiPulses     = 0;
long            hmiArmAt      = 0;       // arm coming in: last position that differed, and when
uint32_t        hmiArmMoveMs  = 0;
uint32_t        lastArmHomeMs = 0;
long            hmiArmSent    = -1;      // last arm position and jaws % reported (-1: none)
long            hmiJawsSent   = -1;
uint32_t        loopMaxUs     = 0;

void publishHmiState() {
    if (hmi.state() == hmiPublished) return;
    hmiPublished = hmi.state();
    proto::Text t;
    t.add("STATE,").add(mission::stateName(hmiPublished)).add(hmi.safe() ? ",1" : ",0");
    desk::frame(t.buf);
}

void replyHmi(const proto::Command& cmd, const char* nak) {   // nak = nullptr: ACK
    proto::Text t;
    t.add(nak ? "NAK," : "ACK,");
    if (cmd.hasSeq) t.add(static_cast<uint32_t>(cmd.seq));
    else            t.add('-');
    if (nak) t.add(',').add(nak);
    desk::frame(t.buf, cmd.type != proto::Cmd::Ping);   // a PING twice a second would fill the USB log
}

// The arm comes in by the encoder and stops before its inner end.
void startArmHome(uint32_t now) {
    hmiArmAt     = armPos();
    hmiArmMoveMs = now;
    armPwmNow    = 0;
    armHoming    = true;
}

void updateArmHome(uint32_t now) {
    if (!armHoming || now - lastArmHomeMs < cfg::PICK_PERIOD_MS) return;
    lastArmHomeMs = now;
    const long pos = armPos();
    if (pos - hmiArmAt >= 2 || hmiArmAt - pos >= 2) {
        hmiArmAt     = pos;
        hmiArmMoveMs = now;
    }
    const bool stuck = now - hmiArmMoveMs >= cfg::PICK_STUCK_MS;
    if (pos > cfg::ARM_IN_STOP_PULSES + cfg::PICK_LIMIT_MARGIN && !stuck) {
        armDrive(-cfg::ARM_IN_PWM);
        return;
    }
    armHoming = false;
    armOff();
    if (stuck) sendEvent(F("WHY"), F("the arm does not move: look at it before trying again"));
}

// MAN,<seq>,<action>: put the arm and the gripper back by hand after a failure. The same moves as the
// letter keys (short, they end by themselves), except ARM_HOME. Returns the NAK reason, nullptr = done.
const char* manualMove(const proto::Command& cmd, uint32_t now) {
    if (!cmd.hasSeq) return "SEQ";
    if (hmi.state() != mission::State::Ready || autoTest.active() || picker.active() || placer.active() ||
        follower.active() || joiner.active() || lineTurn.active() || step != Step::None || biasLeft > 0) return "STATE";
    const char* a = cmd.args;
    if (!strcmp_P(a, PSTR("ARM_HOME"))) {
        stopAll(now, F("arm IN"));   // a push may still be running
        startArmHome(now);
        return nullptr;
    }
    char key = 0;
    if      (!strcmp_P(a, PSTR("ARM_OUT")))    key = '3';
    else if (!strcmp_P(a, PSTR("ARM_IN")))     key = 'e';
    else if (!strcmp_P(a, PSTR("ARM_ZERO")))   key = '9';
    else if (!strcmp_P(a, PSTR("GRIP_OPEN")))  key = '8';
    else if (!strcmp_P(a, PSTR("GRIP_CLOSE"))) key = '7';
    else if (!strcmp_P(a, PSTR("GRIP_ZERO")))  key = 'J';
    else if (!strcmp_P(a, PSTR("GRIP_OPEN_BIT")))  key = '5';
    else if (!strcmp_P(a, PSTR("GRIP_CLOSE_BIT"))) key = '4';
    else return "ARGS";
    gripCount();
    if (key == '3' && armPos() >= cfg::ARM_OUT_MAX_PULSES - cfg::ARM_STOP_EARLY_PULSES)
        sendEvent(F("WHY"), F("the arm is at its OUT limit"));
    if (key == '8' && gripShutMs == 0) sendEvent(F("WHY"), F("counted as open already. If not: Open a bit"));
    if (key == '7' && gripShutMs >= cfg::GRIP_TRAVEL_MS)
        sendEvent(F("WHY"), F("counted as closed already. If not: Close a bit"));
    handle(key, now);
    return nullptr;
}

void onFrame(const char* body, bool fromBt, uint32_t now) {
    const proto::Command cmd = proto::parseCommand(body);
    if (cmd.type == proto::Cmd::Stop) stopEverything(now, F("STOP from the HMI"));   // before anything else
    if (fromBt) {
        lastHmiMs = now;
        if (!hmiLinked) {            // it has just connected: frames only from now on, and tell it everything
            hmiLinked = true;
            desk::btLog(false);
            hmiPublished = mission::State::Boot;
            hmiGyro      = 0xFF;
            hmiArmSent   = -1;
            out.println(F("# HMI connected: Bluetooth carries only its frames, the log goes to USB"));
        }
    }
    if (cmd.type != proto::Cmd::Ping) {
        out.print(F("# HMI says: "));
        out.println(body);
    }
    if (cmd.type == proto::Cmd::Cal) {
        if (!cmd.hasSeq) return replyHmi(cmd, "SEQ");
        const mission::State st = hmi.state();   // nothing moves for it: also allowed after a STOP
        if ((st != mission::State::Ready && st != mission::State::WaitResume && st != mission::State::End) ||
            armBusy() || running || gripPwmNow != 0 ||
            follower.active() || joiner.active() || lineTurn.active() || step != Step::None) return replyHmi(cmd, "STATE");
        replyHmi(cmd, nullptr);
        handle('c', now);
        return;
    }
    if (cmd.type == proto::Cmd::Man) return replyHmi(cmd, manualMove(cmd, now));
    if (cmd.type == proto::Cmd::Start && cmd.hasSeq && hmi.state() == mission::State::Ready) {
        const __FlashStringHelper* no = hmi.mode() == mission::Mode::Match ? F("the match is not programmed yet")
                                                                           : autoProblem(now);
        if (no) {
            replyHmi(cmd, "NOT_READY");
            sendEvent(F("WHY"), no);
            return;
        }
    }
    const mission::Reply r = hmi.onCommand(cmd);
    replyHmi(cmd, r.ack ? nullptr : r.reason);
    publishHmiState();
    if (!r.ack) return;
    if (cmd.type == proto::Cmd::Start) startAuto(now);
    if (cmd.type == proto::Cmd::Stop) hmiStillMs = now;
    if (cmd.type == proto::Cmd::Resume && hmi.state() == mission::State::Recovery) startArmHome(now);
}

// After RESUME: the run cannot go on from the middle, so the arm comes back in (by the encoder, never into
// its inner end) and the robot is READY for a new run from the start position.
void updateRecovery() {
    if (hmi.state() != mission::State::Recovery || armHoming) return;
    sendEvent(F("WHY"), armPos() > 2 * cfg::ARM_IN_STOP_PULSES ? F("the arm is still out: bring it in by hand")
                                                               : F("put the robot back to the start position"));
    hmi.abandonRun();
}

void updateHmi(uint32_t now) {
    using S = mission::State;
    if (hmiLinked && now - lastHmiMs > cfg::HMI_LOST_MS) {
        hmiLinked = false;
        desk::btLog(true);
        out.println(F("# HMI lost: no frame for 2 s"));
        if (cfg::HMI_LOST_STOPS && hmi.state() == S::Running) {
            stopEverything(now, F("HMI lost"));
            hmi.onCommand(proto::parseCommand("STOP"));
            hmiStillMs = now;
        }
    }
    if (hmi.state() == S::Estop) {
        const long p = readPulses(0) + 3 * readPulses(1) + 7 * readPulses(2);
        if (p != hmiPulses) {
            hmiPulses  = p;
            hmiStillMs = now;
        }
        if (now - hmiStillMs >= cfg::HMI_STILL_MS) hmi.motorsStopped();
    }
    updateArmHome(now);
    updateRecovery();
    if (hmi.state() == S::Running && !autoTest.active()) {
        hmi.finished();
        hmiEndMs = now;
    }
    if (hmi.state() == S::End && now - hmiEndMs >= cfg::HMI_END_MS) hmi.newRun();
    publishHmiState();

    const uint8_t g = biasLeft > 0 ? 1 : (imuOk && calibrated) ? 2 : 0;
    if (g != hmiGyro) {
        hmiGyro = g;
        sendEvent(F("GYRO"), g == 2 ? F("READY") : g == 1 ? F("CALIBRATING") : F("NOT_READY"));
    }
    if (hmiLinked && now - lastHbMs >= cfg::HEARTBEAT_PERIOD_MS) {   // HB,<t s>,<x cm>,<state>,<loop max ms>
        lastHbMs = now;
        const float x = autoTest.active() ? autoTest.x(travelledCm()) : -1.0f;
        proto::Text t;
        t.add("HB,").fixed(now, 1000, 1).add(',');
        if (x >= 0.0f) t.fixed(static_cast<uint32_t>(x * 10.0f), 10, 1);
        else           t.add('-');
        t.add(',').add(mission::stateName(hmi.state())).add(',').fixed(loopMaxUs, 1000, 2);
        desk::frame(t.buf, false);
        loopMaxUs = 0;
        if (cfg::US_PORT != 0 && hmi.state() == mission::State::Ready && !scanning && !running && !usLive && !armBusy()) {
            proto::Text u;   // standing still: what the ultrasonic sees now (0.0 = nothing)
            addCm(u.add("EVT,US,"), usCm());
            desk::frame(u.buf, false);
        }
        gripCount();
        const long arm = armPos(), jaws = gripShutMs * 100L / cfg::GRIP_TRAVEL_MS;
        if (!autoTest.active() && (arm != hmiArmSent || jaws != hmiJawsSent)) {   // EVT,ARM,<pulses out>,<jaws % closed>
            hmiArmSent  = arm;
            hmiJawsSent = jaws;
            proto::Text a;
            a.add("EVT,ARM,").add(static_cast<uint32_t>(arm < 0 ? 0 : arm)).add(',').add(static_cast<uint32_t>(jaws));
            desk::frame(a.buf, false);
        }
    }
}

}  // namespace

void setup() {
    desk::begin();
    applyPwm();   // all off
    initSpeedCtl();

    // PWM frequency: left at the Arduino default (about 490 Hz) on every slot. Makeblock's examples
    // switch timers 1 and 2 (slots 1 and 3) to 8 kHz but not timer 4 (slot 2), so the two drive
    // wheels got different PWM: on 30 Nov the slot 1 wheel did not start at PWM 80 while the
    // slot 2 wheel did (220 pulses in 1.5 s). Same frequency = the same PWM means the same push.

    attachInterrupt(motor[0]->getIntNum(), onEncoder<0>, RISING);
    attachInterrupt(motor[1]->getIntNum(), onEncoder<1>, RISING);
    attachInterrupt(motor[2]->getIntNum(), onEncoder<2>, RISING);
    for (gripOut = 0; gripOut < cfg::DC_OUT_COUNT; ++gripOut) gripRun(0);   // every DC output held off
    gripOut = cfg::GRIP_DC_OUT;                                              // (pins not left floating)
    colourPower();   // it answers once the banner below has been printed
    gripShutMs = cfg::GRIP_TRAVEL_MS;  // the jaws are taken as closed at start-up (clear of ultrasonic)
    armZero = readPulses(2);   // and the arm as fully in (e and 9 correct it)

    out.println();
    out.println(F("# ColonyAFIS hw_robot " CFG_FW_VERSION ": motors, encoders, ultrasonic, line follower, IMU"));
    out.print(F("# slots: left wheel "));
    out.print(cfg::DRIVE_LEFT_SLOT);
    out.print(F(", right wheel "));
    out.print(cfg::DRIVE_RIGHT_SLOT);
    out.print(F(", arm motor slot "));
    out.print(cfg::ARM_SLOT);
    out.print(F(", gripper on DC output "));
    out.print(cfg::DC_OUT_NAME[cfg::GRIP_DC_OUT]);
    if (cfg::US_PORT == 0) {
        out.println(F("; ultrasonic not plugged in"));
    } else {
        out.print(F("; ultrasonic port "));
        out.print(cfg::US_PORT);
        out.print(F(" pin "));
        out.println(cfg::US_PIN);
    }
    out.print(F("# line follower port "));
    out.print(cfg::LINE_PORT);
    out.print(F(" (pins "));
    out.print(cfg::LINE_PIN_S1);
    out.print(',');
    out.print(cfg::LINE_PIN_S2);
    out.print(F("), IMU port "));
    out.print(cfg::IMU_PORT);
    out.print(F(", colour sensor port "));
    out.println(cfg::COLOR_PORT);
    out.print(F("# config: wheel signs left "));
    out.print(cfg::DRIVE_LEFT_SIGN);
    out.print(F(" right "));
    out.print(cfg::DRIVE_RIGHT_SIGN);
    out.print(cfg::LINE_S1_IS_LEFT ? F(", S1 = left eye") : F(", S1 = right eye"));
    out.print(cfg::FOLLOW_DIRECTION > 0 ? F(", line following drives ball first")
                                        : F(", line following drives wheels first"));
    out.print(cfg::FOLLOW_EYE_ON_LINE == 'R'   ? F(", right eye on the line")
              : cfg::FOLLOW_EYE_ON_LINE == 'L' ? F(", left eye on the line")
                                               : F(", either eye on the line"));
    out.println(cfg::LINE_EYES_WIDER_THAN_LINE ? F(", eyes wider than the line (zig-zag on its edge)")
                                               : F(", eyes closer than the line"));
    out.println(F("# line following: settled soft 5 after 700 ms; calibrated gyro adds yaw damping and angle feedback on G"));
    out.println(speedCtl ? F("# wheel speed control ON (k switches it)")
                         : F("# wheel speed control OFF (k switches it)"));
    out.println(scanOn ? F("# cube scan while line following ON (o switches it)")
                       : F("# cube scan OFF (ultrasonic not plugged in)"));
    out.print(alignOn ? F("# gripper line-up after a cube ON (j switches it), jaws ")
                      : F("# gripper line-up after a cube OFF (j switches it), jaws "));
    out.print(cfg::GRIP_BEHIND_US_CM, 1);
    out.println(F(" cm behind the ultrasonic"));
    out.println(straightenOn ? F("# straighten after the line-up ON (y switches it)")
                             : F("# straighten after the line-up OFF (y switches it)"));
    out.print(pickOn ? F("# pick after the line-up ON (P switches it), ") : F("# pick after the line-up OFF (P switches it), "));
    printExtra();
    out.println(F(" more after the colour sensor sees the cube (X)"));
    out.println(F("# arm: taken as fully IN now (= 0). If it is not: e brings it in (short pushes, stop once it "
                  "is in; 0 moves along), or 9 once it is in"));
    out.println(F("# gripper: jaws taken as CLOSED now (clear of ultrasonic; pick opens them before reaching)"));
    out.println(F("# left/right = standing behind the robot (wheel end), looking towards the ball"));
    out.println(F("# Battery pack must be ON for the motors. Start with the wheels off the table."));
    printHelp();

    pinMode(cfg::LINE_PIN_S1, INPUT);
    pinMode(cfg::LINE_PIN_S2, INPUT);
    Wire.begin();
    Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);
    imuOk    = imuInit();
    colourOk = colourInit();
    // Auto-calibrate the gyro for 2 s at boot whenever the IMU answers (c redoes it any time).
    if (imuOk) {
        calibrated = false;
        biasLeft   = cfg::IMU_BIAS_SAMPLES;
        biasSum    = 0.0f;
        out.println(F("# IMU: calibrating by itself, keep the robot STILL for 2 s (c recalibrates any time)"));
    }
    lastImuMs = millis();
    desk::onFrames(onFrame);
    hmi.bootDone();
}

void loop() {
    const uint32_t now = millis();
    static uint32_t lastLoopUs = micros();
    const uint32_t us = micros();
    if (us - lastLoopUs > loopMaxUs) loopMaxUs = us - lastLoopUs;
    lastLoopUs = us;
    desk::poll(now, handle);
    updateHmi(now);
    updateJoin(now);
    updateFollow(now);
    updateStep(now);
    updateSide(now);
    updateClose(now);
    updatePick(now);
    updatePlace(now);
    updateAuto(now);
    updateGrip(now);
    updateSpeedCtl(now);

    if (pwm[2] * cfg::ARM_OUT_SIGN > 0 &&
        armPos() >= cfg::ARM_OUT_MAX_PULSES - cfg::ARM_STOP_EARLY_PULSES) {   // whatever drives it
        if (running) stopAll(now, F("arm at its OUT limit"));
        else if (armBusy()) cancelPick(F("arm at its OUT limit"));
        else armOff();
    }
    if (armBusy() && pwm[2] * cfg::ARM_OUT_SIGN < 0 &&
        armPos() <= cfg::ARM_IN_STOP_PULSES) {   // the pick never goes into the inner end (it stops at 30)
        cancelPick(F("arm at its inner limit"));
    }
    if (armPos() < 0) armZero = readPulses(2);   // farther in than 0: here is the new 0 (the OUT limit
                                                 // counts from the innermost place the arm has been)
    if (running) {
        if (now - runStartMs >= runLimitMs) {
            stopAll(now, F("time up"));
        } else if (now - lastReportMs >= cfg::HW_REPORT_MS) {
            report(now);
        }
    }

    if (usLive && !scanning && now - lastUsMs >= 200) {   // the scan pings while following
        lastUsMs = now;
        out.print(F("U,"));
        out.print(now);
        out.print(',');
        out.println(usCm(), 1);
    }

    updateColour(now);

    if (lineLive) {
        const uint8_t s = readLine();
        if (s != lastLine || now - lastLineMs >= 500) {
            lastLine   = s;
            lastLineMs = now;
            out.print(F("N,"));
            out.print(now);
            out.print(',');
            out.print((s >> 1) & 1);
            out.print(',');
            out.println(s & 1);
        }
    }

    // A loose cable or a dip of the supply: set the IMU up again, with the calibration it had. The heading
    // misses what the robot turned meanwhile; everything that steers by it only compares within one move.
    if (!imuOk && imuDropped && now - lastImuTryMs >= cfg::IMU_RETRY_MS) {
        lastImuTryMs = now;
        if (imuSetup()) {
            imuOk = calibrated = true;
            imuDropped = false;
            lastImuMs  = now;
            out.println(F("# IMU answers again, calibration kept"));
        }
        return;
    }

    if (imuOk && now - lastImuMs >= cfg::IMU_PERIOD_MS) {
        const float dt = (now - lastImuMs) / 1000.0f;
        lastImuMs = now;
        if (!imuSample()) {
            imuDropped   = calibrated || imuDropped;
            lastImuTryMs = now;
            imuOk = imuLive = calibrated = false;
            biasLeft = 0;
            // A 180-deg turn goes on by the encoders (line_turn.h), it is not cancelled any more (18 Dec).
            out.println(F("# IMU read failed (cable?) - c to recalibrate when stopped"));
            return;
        }
        if (biasLeft > 0) {                       // calibrating: average gz while still
            if (biasLeft == cfg::IMU_BIAS_SAMPLES) {
                zSign   = acc(2) >= 0.0f ? 1.0f : -1.0f;
                minRate = maxRate = gyro(2);
                level   = true;
            }
            if (acc(2) * zSign < 0.70f || acc(2) * zSign > 1.30f ||
                fabsf(acc(0)) > 0.35f || fabsf(acc(1)) > 0.35f) level = false;
            if (gyro(2) < minRate) minRate = gyro(2);
            if (gyro(2) > maxRate) maxRate = gyro(2);
            biasSum += gyro(2);
            if (--biasLeft == 0) {
                if (!level || maxRate - minRate > 3.0f || fabsf(biasSum / cfg::IMU_BIAS_SAMPLES) > 15.0f) {
                    out.println(F("# IMU: gyro moved or tilted during calibration - keep flat & still and press c"));
                    return;
                }
                calibrated = true;
                gyroBiasZ  = biasSum / cfg::IMU_BIAS_SAMPLES;
                headingDeg = 0.0f;
                out.print(F("# IMU: gyro READY, z bias "));
                out.print(gyroBiasZ, 3);
                out.print(F(" deg/s (zSign "));
                out.print(zSign > 0.0f ? F("+1") : F("-1"));
                out.println(F("), heading set to 0"));
            }
        } else {
            const float rate = (gyro(2) - gyroBiasZ) * zSign;
            yawRateDegS = rate;
            headingDeg += rate * dt;
            damper.sample(rate);
        }
        if (imuLive && now - lastImuPrintMs >= 200) {
            lastImuPrintMs = now;
            out.print(F("G,"));
            out.print(now);
            for (uint8_t i = 0; i < 3; ++i) {
                out.print(',');
                out.print(acc(i), 3);
            }
            for (uint8_t i = 0; i < 3; ++i) {
                out.print(',');
                out.print(gyro(i), 2);
            }
            out.print(',');
            out.println(headingDeg, 1);
        }
    }
}
