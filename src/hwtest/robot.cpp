// Robot test (assembled robot, 30 Nov 2026): motors, encoders and the ultrasonic in one program.
// Colour, IMU and line follower keys come next, in this same program.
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
// Other: a faster  d slower  z encoders to 0  u ultrasonic live on/off  p status  v version  h help
//
// While a motor runs, 10 lines a second:
//   E,<t ms>,<pwm1>,<pwm2>,<pwm3>,<enc1>,<enc2>,<enc3>,<speed1>,<speed2>,<speed3>
//     enc = encoder pulses since the last z, speed = pulses per second
// When it stops:
//   T,<ran ms>,<pulses 1>,<pulses 2>,<pulses 3>     pulses gained during this run
// Ultrasonic live: U,<t ms>,<cm>   (0 = no echo within cfg::US_MAX_CM)

#include <Arduino.h>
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
    out.println(F("# s or space STOP, a faster, d slower, z encoders to 0, u ultrasonic live, p status, v, h"));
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
    out.println(F("# ColonyAFIS hw_robot " CFG_FW_VERSION ": motors, encoders, ultrasonic"));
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
    out.println(F("# Battery pack must be ON for the motors. Start with the wheels off the table."));
    printHelp();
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
}
