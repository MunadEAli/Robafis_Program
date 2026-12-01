// Robot test (assembled robot, 30 Nov 2026): motors, encoders, ultrasonic, line follower and IMU.
// Colour sensor keys come next, in this same program.
//
//   Upload:  pio run -e hw_robot -t upload      (battery pack ON: USB alone cannot turn the motors)
//   Monitor: pio device monitor -e hw_robot
//
// SAFETY: every motor command stops by itself (wheels after cfg::HW_RUN_MS, slot 3 after
// cfg::HW_NUDGE_MS for the arm). s or the space bar stops everything at once. Works from the phone too.
//
// Single motors, raw direction (to find out which way is which):
//   1 / q   slot 1 (left wheel)   +PWM / -PWM
//   2 / w   slot 2 (right wheel)  +PWM / -PWM
//   3 / e   slot 3 (arm, rack)    +PWM / -PWM   (short nudge)
// Whole robot (uses cfg::DRIVE_LEFT_SIGN / DRIVE_RIGHT_SIGN):
//   f forward   b backward   l spin left   r spin right
// Other: a faster  d slower  z encoders to 0  p status  v version  h help
// Sensors: u ultrasonic live  n line follower live  i IMU live  c IMU calibrate
//
// While a motor runs, 10 lines a second:
//   E,<t ms>,<pwm1>,<pwm2>,<pwm3>,<enc1>,<enc2>,<enc3>,<speed1>,<speed2>,<speed3>
//     enc = encoder pulses since the last z, speed = pulses per second
// When it stops:
//   T,<ran ms>,<pulses 1>,<pulses 2>,<pulses 3>     pulses gained during this run
// Ultrasonic live: U,<t ms>,<cm>   (0 = no echo within cfg::US_MAX_CM)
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
#include "desk_io.h"

namespace {

Print& out = desk::out();

constexpr uint8_t N = 3;   // motors under test: left wheel, right wheel, slot 3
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

// ---------- Line follower ----------
bool     lineLive    = false;
uint8_t  lastLine    = 0xFF;
uint32_t lastLineMs  = 0;

uint8_t readLine() {
    return (digitalRead(cfg::LINE_PIN_S1) << 1) | digitalRead(cfg::LINE_PIN_S2);
}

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
uint16_t biasLeft    = 0;      // > 0 while calibrating
float    biasSum     = 0.0f;

bool mpuWrite(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(cfg::IMU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(v);
    return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(cfg::IMU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(cfg::IMU_I2C_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

bool imuInit() {
    uint8_t who = 0;
    if (!mpuRead(MPU_WHO_AM_I, &who, 1)) {
        out.println(F("# IMU: no answer at I2C 0x68 (check the cable, port 6)"));
        return false;
    }
    out.print(F("# IMU: WHO_AM_I 0x"));
    out.print(who, HEX);
    out.println(who == 0x68 ? F(" (MPU-6050, as expected)") : F(" (unexpected!)"));
    return mpuWrite(MPU_PWR_MGMT_1, 0x01)            // awake, clock from the X gyro
        && mpuWrite(MPU_CONFIG, cfg::IMU_DLPF_CFG)   // low-pass 44 Hz
        && mpuWrite(MPU_GYRO_CONFIG, 0x08)           // +-500 deg/s
        && mpuWrite(MPU_ACCEL_CONFIG, 0x00);         // +-2 g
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

void start(int16_t p1, int16_t p2, int16_t p3, uint16_t limitMs, uint32_t now) {
    pwm[0] = p1;
    pwm[1] = p2;
    pwm[2] = p3;
    for (uint8_t i = 0; i < N; ++i) {
        runStart[i] = readPulses(i);
        lastPos[i]  = runStart[i];
    }
    running      = true;
    runStartMs   = now;
    runLimitMs   = limitMs;
    lastReportMs = now;
    applyPwm();
    out.print(F("# run "));
    out.print(p1);
    out.print(',');
    out.print(p2);
    out.print(',');
    out.print(p3);
    out.print(F(" for "));
    out.print(limitMs);
    out.print(F(" ms"));
    desk::endReply(now);
}

void stopAll(uint32_t now, const __FlashStringHelper* why) {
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
    out.print(F("# stopped: "));
    out.println(why);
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

// One ultrasonic ping (same method as hw_ultrasonic). Returns cm, 0 = no echo.
float usCm() {
    pinMode(cfg::US_PIN, OUTPUT);
    digitalWrite(cfg::US_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(cfg::US_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(cfg::US_PIN, LOW);
    pinMode(cfg::US_PIN, INPUT);
    const uint32_t us = pulseIn(cfg::US_PIN, HIGH, cfg::US_TIMEOUT_US);
    return us / 58.0f;
}

void printHelp() {
    out.println(F("# 1/q left wheel +/-, 2/w right wheel +/-, 3/e arm +/- (raw direction)"));
    out.println(F("# f forward, b backward, l spin left, r spin right (uses the wheel signs in config.h)"));
    out.println(F("# s or space STOP, a faster, d slower, z encoders to 0, p status, v, h"));
    out.println(F("# u ultrasonic live, n line follower live, i IMU live, c IMU calibrate (keep still 2 s)"));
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
    out.print(F(", ultrasonic "));
    out.print(usCm(), 1);
    out.print(F(" cm"));
    desk::endReply(now);
}

bool handle(char c, uint32_t now) {
    const int16_t p  = speedPwm;
    const int16_t pl = p * cfg::DRIVE_LEFT_SIGN;
    const int16_t pr = p * cfg::DRIVE_RIGHT_SIGN;
    switch (c) {
        case 's':
        case ' ':
            stopAll(now, F("STOP command"));
            out.print(F("# all motors off"));
            desk::endReply(now);
            return true;
        case '1': start( p, 0, 0, cfg::HW_RUN_MS, now); return true;
        case 'q': start(-p, 0, 0, cfg::HW_RUN_MS, now); return true;
        case '2': start(0,  p, 0, cfg::HW_RUN_MS, now); return true;
        case 'w': start(0, -p, 0, cfg::HW_RUN_MS, now); return true;
        case '3': start(0, 0,  p, cfg::HW_NUDGE_MS, now); return true;
        case 'e': start(0, 0, -p, cfg::HW_NUDGE_MS, now); return true;
        case 'f': start( pl,  pr, 0, cfg::HW_RUN_MS, now); return true;
        case 'b': start(-pl, -pr, 0, cfg::HW_RUN_MS, now); return true;
        case 'l': start(-pl,  pr, 0, cfg::HW_RUN_MS, now); return true;
        case 'r': start( pl, -pr, 0, cfg::HW_RUN_MS, now); return true;
        case 'a':   // faster (letters, not [ ]: those need AltGr on a French keyboard)
        case 'd':   // slower
            if (c == 'a') speedPwm = (speedPwm > 255 - cfg::HW_PWM_STEP) ? 255 : speedPwm + cfg::HW_PWM_STEP;
            else speedPwm = (speedPwm < cfg::HW_PWM_MIN + cfg::HW_PWM_STEP) ? cfg::HW_PWM_MIN : speedPwm - cfg::HW_PWM_STEP;
            out.print(F("# speed PWM "));
            out.print(speedPwm);
            out.print(F(" of 255"));
            desk::endReply(now);
            return true;
        case 'z':
            noInterrupts();
            for (uint8_t i = 0; i < N; ++i) motor[i]->setPulsePos(0);
            interrupts();
            out.print(F("# encoders set to 0"));
            desk::endReply(now);
            return true;
        case 'u':
            usLive = !usLive;
            out.print(usLive ? F("# ultrasonic live ON") : F("# ultrasonic live OFF"));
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
                biasLeft = cfg::IMU_BIAS_SAMPLES;
                biasSum  = 0.0f;
                out.print(F("# IMU: calibrating, keep the robot STILL for 2 s"));
            } else {
                out.print(F("# IMU not found"));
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

}  // namespace

void setup() {
    desk::begin();
    applyPwm();   // all off

    // 8 kHz PWM on timers 1 and 2 (slots 1 and 3), as in Makeblock's MegaPi examples: quieter motors.
    TCCR1A = _BV(WGM10);
    TCCR1B = _BV(CS11) | _BV(WGM12);
    TCCR2A = _BV(WGM21) | _BV(WGM20);
    TCCR2B = _BV(CS21);

    attachInterrupt(motor[0]->getIntNum(), onEncoder<0>, RISING);
    attachInterrupt(motor[1]->getIntNum(), onEncoder<1>, RISING);
    attachInterrupt(motor[2]->getIntNum(), onEncoder<2>, RISING);

    out.println();
    out.println(F("# ColonyAFIS hw_robot " CFG_FW_VERSION ": motors, encoders, ultrasonic, line follower, IMU"));
    out.print(F("# slots: left wheel "));
    out.print(cfg::DRIVE_LEFT_SLOT);
    out.print(F(", right wheel "));
    out.print(cfg::DRIVE_RIGHT_SLOT);
    out.print(F(", arm motor slot "));
    out.print(cfg::ARM_SLOT);
    out.print(F("; ultrasonic port "));
    out.print(cfg::US_PORT);
    out.print(F(" pin "));
    out.println(cfg::US_PIN);
    out.print(F("# line follower port "));
    out.print(cfg::LINE_PORT);
    out.print(F(" (pins "));
    out.print(cfg::LINE_PIN_S1);
    out.print(',');
    out.print(cfg::LINE_PIN_S2);
    out.print(F("), IMU port "));
    out.println(cfg::IMU_PORT);
    out.println(F("# Battery pack must be ON for the motors. Start with the wheels off the table."));
    printHelp();

    pinMode(cfg::LINE_PIN_S1, INPUT);
    pinMode(cfg::LINE_PIN_S2, INPUT);
    Wire.begin();
    Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);
    imuOk = imuInit();
    lastImuMs = millis();
}

void loop() {
    const uint32_t now = millis();
    desk::poll(now, handle);

    if (running) {
        if (now - runStartMs >= runLimitMs) {
            stopAll(now, F("time up"));
        } else if (now - lastReportMs >= cfg::HW_REPORT_MS) {
            report(now);
        }
    }

    if (usLive && now - lastUsMs >= 200) {
        lastUsMs = now;
        out.print(F("U,"));
        out.print(now);
        out.print(',');
        out.println(usCm(), 1);
    }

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

    if (imuOk && now - lastImuMs >= cfg::IMU_PERIOD_MS) {
        const float dt = (now - lastImuMs) / 1000.0f;
        lastImuMs = now;
        if (!imuSample()) {
            out.println(F("# IMU read failed (cable?) - i to retry"));
            imuOk = imuLive = false;
            return;
        }
        if (biasLeft > 0) {                       // calibrating: average gz while still
            biasSum += gyro(2);
            if (--biasLeft == 0) {
                gyroBiasZ  = biasSum / cfg::IMU_BIAS_SAMPLES;
                headingDeg = 0.0f;
                out.print(F("# IMU: gyro z bias "));
                out.print(gyroBiasZ, 3);
                out.println(F(" deg/s, heading set to 0"));
            }
        } else {
            headingDeg += (gyro(2) - gyroBiasZ) * dt;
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
