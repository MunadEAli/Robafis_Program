#pragma once
// Wheel speed control (first piece of DRIVE): makes a wheel turn at the speed asked for, whatever
// the motor, the weight on it or the battery. Pure logic, no Arduino: tested on the PC in
// test/test_wheel_speed.
//
// Why: 8 Dec 2026, both new motors on the floor at PWM 140 (hw_robot f): right wheel 420 pulses/s,
// left 490. The same PWM does not give the same speed, so the robot curves to the right.
//
// The request stays in "PWM units" (-255..255, + = forward), so the line follower and the drive
// keys do not change; ppsPerPwm turns it into a target speed in encoder pulses per second.
// The wheel has a TRIM, a learned factor (+0.15 = this wheel needs 15 % more power than asked):
//
//     pwm = request x (1 + trim) + kp x (target - speed)
//
// - measure() (every period) compares the pulses the wheel really made with the pulses the
//   requests of that same period asked for, and moves the trim a little (integral). The trim
//   settles on the wheel's steady difference and is kept from one run to the next.
// - The kp part reacts at once when the wheel lags behind a change (limited to +-kpLimit PWM).
// - The error is multiplied by the sign of the request, so one trim works forwards and backwards.
// - Right after a start or a change of direction the wheel is still speeding up: no learning for
//   settleS seconds. While the line follower switches between two requests, the speeding up and
//   slowing down errors cancel out, so the trim still settles on the right value.

#include <stdint.h>

namespace wheelspeed {

constexpr int16_t PWM_LIMIT = 255;

struct Params {
    float ppsPerPwm = 3.2f;     // target speed per PWM unit of request, pulses/s
    float refPps    = 450.0f;   // typical speed: an error this big changes the trim by ki per second
    float kp        = 0.1f;     // PWM per pulse/s of error, at once
    float kpLimit   = 40.0f;    // largest kp part, PWM (a reversal must not kick the wheel)
    float ki        = 1.0f;     // trim learning rate, per second
    float trimLimit = 0.4f;     // largest trim either way (+-40 %)
    float filter    = 0.5f;     // 0..1, weight of the newest speed sample (kp part only)
    float settleS   = 0.15f;    // no learning this long after a start or a change of direction
};

class Wheel {
public:
    Wheel() = default;
    explicit Wheel(const Params& p) : p_(p) {}

    void setParams(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }

    // A controlled move starts: forget the old speed (the wheel was stopped or not controlled).
    // encFwd = encoder count, + = forward. The trim is kept.
    void start(int32_t encFwd, uint32_t now) {
        lastEnc_       = encFwd;
        lastMeasureMs_ = now;
        lastOutMs_     = now;
        reqMsSum_      = 0.0f;
        speed_         = 0.0f;
        request_       = 0;
        lastSign_      = 0;
        settle_        = p_.settleS;
    }

    // The PWM for this request (PWM units, + = forward), from the trim and the last speed.
    int16_t output(int16_t request, uint32_t now) {
        addRequestTime(now);
        const int8_t sign = request > 0 ? 1 : (request < 0 ? -1 : 0);
        if (sign != 0 && sign != lastSign_) settle_ = p_.settleS;   // started or reversed
        lastSign_ = sign;
        request_  = request;
        if (request == 0) return 0;
        float fb = p_.kp * (target() - speed_);
        if (fb >  p_.kpLimit) fb =  p_.kpLimit;
        if (fb < -p_.kpLimit) fb = -p_.kpLimit;
        float out = static_cast<float>(request) * (1.0f + trim_) + fb;
        if (out >  PWM_LIMIT) out =  PWM_LIMIT;
        if (out < -PWM_LIMIT) out = -PWM_LIMIT;
        return static_cast<int16_t>(out >= 0.0f ? out + 0.5f : out - 0.5f);
    }

    // Every period: the wheel's speed over the period, then learn the trim.
    void measure(int32_t encFwd, uint32_t now) {
        const uint32_t dtMs = now - lastMeasureMs_;
        if (dtMs == 0) return;
        addRequestTime(now);
        const float avgRequest = reqMsSum_ / static_cast<float>(dtMs);   // over this same period
        reqMsSum_      = 0.0f;
        lastMeasureMs_ = now;

        const float dtS = static_cast<float>(dtMs) / 1000.0f;
        const float raw = static_cast<float>(encFwd - lastEnc_) / dtS;
        lastEnc_ = encFwd;
        speed_ += p_.filter * (raw - speed_);

        if (request_ == 0 || avgRequest == 0.0f) return;
        if (settle_ > 0.0f) {
            settle_ -= dtS;
            return;
        }
        const float err = (avgRequest * p_.ppsPerPwm - raw) * (avgRequest > 0.0f ? 1.0f : -1.0f);
        trim_ += p_.ki * (err / p_.refPps) * dtS;
        if (trim_ >  p_.trimLimit) trim_ =  p_.trimLimit;
        if (trim_ < -p_.trimLimit) trim_ = -p_.trimLimit;
    }

    float target() const { return static_cast<float>(request_) * p_.ppsPerPwm; }
    float speed() const { return speed_; }     // pulses/s, + = forward (filtered)
    float trim() const { return trim_; }
    void resetTrim() { trim_ = 0.0f; }

private:
    // Adds the time the current request has been in force, for the average over the period.
    void addRequestTime(uint32_t now) {
        reqMsSum_ += static_cast<float>(request_) * static_cast<float>(now - lastOutMs_);
        lastOutMs_ = now;
    }

    Params   p_;
    int32_t  lastEnc_       = 0;
    uint32_t lastMeasureMs_ = 0;
    uint32_t lastOutMs_     = 0;
    float    reqMsSum_      = 0.0f;   // request x ms since the last measure()
    float    speed_         = 0.0f;
    float    trim_          = 0.0f;
    float    settle_        = 0.0f;
    int16_t  request_       = 0;
    int8_t   lastSign_      = 0;
};

}  // namespace wheelspeed
