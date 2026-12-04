// Wheels desk test: just turn the two drive wheels (left slot cfg::DRIVE_LEFT_SLOT, right
// cfg::DRIVE_RIGHT_SLOT), nothing else.
//
//   Upload:  pio run -e hw_wheels -t upload      (battery pack ON: USB alone cannot turn the motors)
//   Monitor: pio device monitor -e hw_wheels
//
// Keys:
//   f  both wheels forward (robot drives ball first)    b  both wheels backward
//   1  left wheel only, forward                         2  right wheel only, forward
//   s or space  stop      a faster   d slower      h help
// The wheels keep turning until s or space (or cfg::WHEELS_MAX_RUN_MS as a safety net).
//
// While turning, every 0.5 s:
//   W,<t ms>,<pwm left>,<pwm right>,<pulses left>,<pulses right>   pulses counted since this start

#include <Arduino.h>
#include <MeMegaPi.h>
#include "config.h"
#include "desk_io.h"

namespace {

Print& out = desk::out();

MeEncoderOnBoard left(cfg::DRIVE_LEFT_SLOT);
MeEncoderOnBoard right(cfg::DRIVE_RIGHT_SLOT);

uint8_t  speedPwm   = cfg::HW_PWM_START;
int16_t  pwmL       = 0;      // what each motor gets now (0 = stopped)
int16_t  pwmR       = 0;
uint32_t startMs    = 0;
uint32_t lastReport = 0;

void onLeft()  { if (digitalRead(left.getPortB()) == 0) left.pulsePosMinus();  else left.pulsePosPlus(); }
void onRight() { if (digitalRead(right.getPortB()) == 0) right.pulsePosMinus(); else right.pulsePosPlus(); }

long pulses(MeEncoderOnBoard& m) {
    noInterrupts();                // a long is 4 bytes: don't read it half-updated
    const long p = m.getPulsePos();
    interrupts();
    return p;
}

// dirL / dirR: +1 forward, -1 backward, 0 off. Forward = towards the ball (cfg signs).
void drive(int8_t dirL, int8_t dirR, uint32_t now) {
    pwmL = dirL * cfg::DRIVE_LEFT_SIGN * static_cast<int16_t>(speedPwm);
    pwmR = dirR * cfg::DRIVE_RIGHT_SIGN * static_cast<int16_t>(speedPwm);
    noInterrupts();
    left.setPulsePos(0);
    right.setPulsePos(0);
    interrupts();
    left.setMotorPwm(pwmL);
    right.setMotorPwm(pwmR);
    startMs = lastReport = now;
}

bool turning() { return pwmL != 0 || pwmR != 0; }

void report(uint32_t now) {
    out.print(F("W,"));
    out.print(now);
    out.print(',');
    out.print(pwmL);
    out.print(',');
    out.print(pwmR);
    out.print(',');
    out.print(pulses(left));
    out.print(',');
    out.println(pulses(right));
}

void stop(uint32_t now, const __FlashStringHelper* why) {
    if (!turning()) return;
    report(now);
    pwmL = pwmR = 0;
    left.setMotorPwm(0);
    right.setMotorPwm(0);
    out.print(F("# stopped after "));
    out.print(now - startMs);
    out.print(F(" ms: "));
    out.println(why);
}

void printHelp() {
    out.println(F("# f forward, b backward, 1 left wheel only, 2 right wheel only, s or space stop"));
    out.println(F("# a faster, d slower, h help.  W,t_ms,pwm_left,pwm_right,pulses_left,pulses_right"));
}

bool handle(char c, uint32_t now) {
    switch (c) {
        case 'f': drive( 1,  1, now); out.print(F("# both wheels forward")); break;
        case 'b': drive(-1, -1, now); out.print(F("# both wheels backward")); break;
        case '1': drive( 1,  0, now); out.print(F("# left wheel forward")); break;
        case '2': drive( 0,  1, now); out.print(F("# right wheel forward")); break;
        case 's':
        case ' ':
            if (turning()) stop(now, F("stop key"));
            else out.println(F("# already stopped"));
            return true;
        case 'a':
        case 'd':
            if (c == 'a') speedPwm = (speedPwm > 255 - cfg::HW_PWM_STEP) ? 255 : speedPwm + cfg::HW_PWM_STEP;
            else speedPwm = (speedPwm < cfg::HW_PWM_MIN + cfg::HW_PWM_STEP) ? cfg::HW_PWM_MIN : speedPwm - cfg::HW_PWM_STEP;
            out.print(F("# speed PWM "));
            out.print(speedPwm);
            out.print(F(" (for the next start)"));
            break;
        case 'h':
        case '?':
            printHelp();
            return true;
        default:
            return false;
    }
    if (c != 'a' && c != 'd') {
        out.print(F(" at PWM "));
        out.print(speedPwm);
        out.print(F(", s or space stops"));
    }
    desk::endReply(now);
    return true;
}

}  // namespace

void setup() {
    desk::begin();
    left.setMotorPwm(0);
    right.setMotorPwm(0);
    attachInterrupt(left.getIntNum(), onLeft, RISING);
    attachInterrupt(right.getIntNum(), onRight, RISING);

    out.println();
    out.print(F("# ColonyAFIS hw_wheels " CFG_FW_VERSION ": left wheel slot "));
    out.print(cfg::DRIVE_LEFT_SLOT);
    out.print(F(", right wheel slot "));
    out.print(cfg::DRIVE_RIGHT_SLOT);
    out.print(F(", speed PWM "));
    out.println(speedPwm);
    out.println(F("# Battery pack must be ON for the motors."));
    printHelp();
}

void loop() {
    const uint32_t now = millis();
    desk::poll(now, handle);
    if (!turning()) return;
    if (now - startMs >= cfg::WHEELS_MAX_RUN_MS) {
        stop(now, F("safety time up"));
    } else if (now - lastReport >= cfg::WHEELS_REPORT_MS) {
        lastReport = now;
        report(now);
    }
}
