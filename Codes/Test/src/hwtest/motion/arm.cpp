// Arm desk test (plan step 7): the rack-and-pinion arm motor on cfg::ARM_SLOT (slot 3, Munad 4 Dec 2026).
// For now short pushes by key, to see which way the arm moves; homing and position come later.
//
//   Upload:  pio run -e hw_arm -t upload      (battery pack ON: USB alone cannot turn the motor)
//   Monitor: pio device monitor -e hw_arm
//
// SAFETY: each push stops by itself after the push time (cfg::ARM_PUSH_MS). s or space stops at once.
//
// Keys:
//   g  one push in the + direction (positive PWM)
//   b  one push in the - direction (negative PWM), to undo a g
//   a faster  d slower  t push time 100/200/400/800 ms  z encoder to 0  p status  v version  h help
//
// When a push ends:
//   P,<+ or ->,<pwm>,<ran ms>,<encoder pulses gained>,<encoder total>
//     encoder pulses: the arm motor has an encoder, so 0 means it did not move (or no battery)

#include <Arduino.h>
#include <MeMegaPi.h>
#include "config.h"
#include "desk_io.h"

namespace {

Print& out = desk::out();

MeEncoderOnBoard arm(cfg::ARM_SLOT);

uint8_t  speedPwm   = cfg::ARM_PWM_START;
uint8_t  pushIdx    = cfg::ARM_PUSH_DEFAULT;
int16_t  pwmNow     = 0;          // what the motor gets right now (0 = stopped)
uint32_t pushStart  = 0;
long     pulses0    = 0;

void onEncoder() {
    if (digitalRead(arm.getPortB()) == 0) arm.pulsePosMinus();
    else                                   arm.pulsePosPlus();
}

long readPulses() {
    noInterrupts();                // a long is 4 bytes: don't read it half-updated
    const long p = arm.getPulsePos();
    interrupts();
    return p;
}

void printHelp() {
    out.println(F("# g one push + direction, b one push - direction, s or space stop"));
    out.println(F("# a faster, d slower, t push time, z encoder to 0, p status, v version, h help"));
    out.println(F("# P,dir,pwm,ran_ms,pulses_gained,pulses_total = one finished push"));
}

void printStatus(uint32_t now) {
    out.print(F("# speed PWM "));
    out.print(speedPwm);
    out.print(F(", push "));
    out.print(cfg::ARM_PUSH_MS[pushIdx]);
    out.print(F(" ms, encoder "));
    out.print(readPulses());
    desk::endReply(now);
}

void endPush(uint32_t now, const __FlashStringHelper* why) {
    if (pwmNow == 0) return;
    const int16_t was = pwmNow;
    pwmNow = 0;
    arm.setMotorPwm(0);
    const long p = readPulses();
    out.print(F("P,"));
    out.print(was > 0 ? '+' : '-');
    out.print(',');
    out.print(was > 0 ? was : -was);
    out.print(',');
    out.print(now - pushStart);
    out.print(',');
    out.print(p - pulses0);
    out.print(',');
    out.println(p);
    out.print(F("# stopped: "));
    out.println(why);
}

void startPush(uint32_t now, int8_t dir) {
    pwmNow    = dir * static_cast<int16_t>(speedPwm);
    pushStart = now;
    pulses0   = readPulses();
    arm.setMotorPwm(pwmNow);
    out.print(dir > 0 ? F("# push + at PWM ") : F("# push - at PWM "));
    out.print(speedPwm);
    out.print(F(" for "));
    out.print(cfg::ARM_PUSH_MS[pushIdx]);
    out.print(F(" ms"));
    desk::endReply(now);
}

bool handle(char c, uint32_t now) {
    switch (c) {
        case 'g':
        case 'b':
            if (pwmNow != 0) return true;    // a held key: let the push finish first
            startPush(now, c == 'g' ? 1 : -1);
            return true;
        case 's':
        case ' ':
            if (pwmNow != 0) endPush(now, F("stop key"));
            else out.println(F("# already stopped"));
            return true;
        case 'a':
        case 'd':
            if (c == 'a') speedPwm = (speedPwm > 255 - cfg::HW_PWM_STEP) ? 255 : speedPwm + cfg::HW_PWM_STEP;
            else speedPwm = (speedPwm < cfg::HW_PWM_MIN + cfg::HW_PWM_STEP) ? cfg::HW_PWM_MIN : speedPwm - cfg::HW_PWM_STEP;
            printStatus(now);
            return true;
        case 't':
            pushIdx = (pushIdx + 1) % cfg::ARM_PUSH_CHOICES;
            printStatus(now);
            return true;
        case 'z':
            noInterrupts();
            arm.setPulsePos(0);
            interrupts();
            printStatus(now);
            return true;
        case 'p':
            printStatus(now);
            return true;
        case 'v':
            out.print(F("# VER," CFG_FW_VERSION ",hw_arm," __DATE__ " " __TIME__));
            desk::endReply(now);
            return true;
        case 'h':
        case '?':
            printHelp();
            return true;
        default:
            return false;
    }
}

}  // namespace

void setup() {
    desk::begin();
    arm.setMotorPwm(0);
    attachInterrupt(arm.getIntNum(), onEncoder, RISING);

    out.println();
    out.print(F("# ColonyAFIS hw_arm " CFG_FW_VERSION ": arm motor on slot "));
    out.println(cfg::ARM_SLOT);
    out.println(F("# Battery pack must be ON for the motor."));
    printHelp();
    printStatus(millis());
}

void loop() {
    const uint32_t now = millis();
    desk::poll(now, handle);
    if (pwmNow != 0 && now - pushStart >= cfg::ARM_PUSH_MS[pushIdx]) endPush(now, F("push time up"));
}
