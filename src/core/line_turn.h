#pragma once
// 180-degree turn on the line, catching the left-eye black edge on the opposite heading.
// Pure logic, no Arduino: tested on the PC by test/test_line_follow.
#include "config.h"
#include "core/line_follow.h"

namespace linefollow {

// Forward-positive encoder counts. Gyro or encoder geometry bounds the search window,
// and the optical line sensor determines where wheel power is cut and verified.
class LineTurn {
public:
    enum class State : uint8_t { Idle, Brake, Spin, Verify, Back, Aligned, Missed, Fault };

    State state() const { return state_; }
    bool active() const {
        return state_ == State::Brake || state_ == State::Spin || state_ == State::Verify ||
               state_ == State::Back;
    }
    void cancel() { state_ = State::Idle; }
    bool usesGyro() const { return gyro_; }
    uint8_t backs() const { return backs_; }   // times it had to turn back onto the stripe
    // Degrees turned since the start, + in the direction of the turn.
    float angle(float heading) const { return dir_ * (heading - heading0_); }

    void start(uint32_t now, bool gyro = false, bool turnLeft = true) {
        gyro_ = gyro;
        dir_  = turnLeft ? 1 : -1;
        since_ = now;
        state_ = State::Brake;
        cleared_ = candidate_ = false;
        backs_ = 0;
        move_  = dir_;
    }

    Wheels update(uint32_t now, int32_t left, int32_t right, Eyes eyes,
                  float heading = 0.0f, bool fresh = false) {
        if (state_ == State::Brake && now - since_ < cfg::LINE_TURN_SETTLE_MS) return {0, 0};
        if (active() && gyro_ && !fresh) {
            state_ = State::Fault;
            return {0, 0};
        }
        const bool target = eyes.leftBlack && !eyes.rightBlack;
        if (state_ == State::Brake) {
            heading0_ = heading;
            l0_ = left;
            r0_ = right;
            since_ = now;
            state_ = State::Spin;
        }
        const float degrees = angle(heading);
        if (state_ == State::Verify) {
            if (gyro_ && (degrees < cfg::LINE_TURN_MIN_DEG || degrees > cfg::LINE_TURN_MAX_DEG))
                candidate_ = false;
            if (!target) candidate_ = false;
            if (now - since_ < cfg::LINE_TURN_SETTLE_MS) return {0, 0};
            if (target && candidate_) {
                state_ = State::Aligned;
            } else if (backs_ < cfg::LINE_TURN_BACKS) {   // rolled past it: slowly back
                ++backs_;
                move_     = -move_;
                since_    = now;
                backFrom_ = degrees;
                backL_    = left;
                candidate_ = false;
                state_    = State::Back;
            } else {
                state_ = State::Missed;
            }
            return {0, 0};
        }
        if (state_ == State::Back) {
            if (target && candidate_) {
                since_ = now;
                state_ = State::Verify;
                return {0, 0};
            }
            candidate_ = target;
            const float   moved = gyro_ ? degrees - backFrom_ : (left - backL_) / cfg::SPIN_PULSES_PER_DEG;
            if (now - since_ >= cfg::LINE_TURN_BACK_MS || moved > cfg::LINE_TURN_BACK_DEG ||
                moved < -cfg::LINE_TURN_BACK_DEG) {
                state_ = State::Missed;
                return {0, 0};
            }
            return {static_cast<int16_t>(-move_ * cfg::TURN_PWM), static_cast<int16_t>(move_ * cfg::TURN_PWM)};
        }
        if (state_ != State::Spin) return {0, 0};
        const int32_t l = dir_ * (l0_ - left), r = dir_ * (right - r0_);
        const int32_t mean = (l + r) / 2;
        if (now - since_ >= cfg::LINE_TURN_TIMEOUT_MS || l < -8 || r < -8 ||
            l - r > 60 || r - l > 60 || (now - since_ >= 400 && (l < 5 || r < 5))) {
            state_ = State::Fault;
            return {0, 0};
        }
        if (gyro_ && (degrees < -3.0f || (mean > 100 && degrees < 5.0f))) {
            state_ = State::Fault;
            return {0, 0};
        }
        // Keep the encoder ceiling even when gyro data looks valid.
        if (mean >= cfg::LINE_TURN_LIMIT || (gyro_ && degrees >= cfg::LINE_TURN_MAX_DEG)) {
            state_ = State::Missed;
            return {0, 0};
        }
        const bool nearReturn = gyro_ ? degrees >= cfg::LINE_TURN_MIN_DEG : mean >= cfg::LINE_TURN_MIN;
        if (!eyes.leftBlack && !eyes.rightBlack && !nearReturn) cleared_ = true;
        const bool seen = cleared_ && nearReturn && target;
        if (seen && candidate_) {
            state_ = State::Verify;
            since_ = now;
            return {0, 0};
        }
        candidate_ = seen;
        const bool slow = gyro_ ? degrees >= cfg::LINE_TURN_SLOW_DEG : mean >= cfg::LINE_TURN_SLOW;
        const int16_t speed = !slow ? cfg::FOLLOW_SEARCH_PWM : cfg::TURN_SLOW_PWM;
        return {static_cast<int16_t>(-dir_ * speed), static_cast<int16_t>(dir_ * speed)};
    }

private:
    State    state_    = State::Idle;
    uint32_t since_    = 0;
    int32_t  l0_       = 0;
    int32_t  r0_       = 0;
    float    heading0_ = 0.0f;
    float    backFrom_ = 0.0f;   // where a turn back started: deg, left wheel pulses
    int32_t  backL_    = 0;
    int8_t   move_     = 1;      // direction of the last move, + = left
    uint8_t  backs_    = 0;
    bool     gyro_     = false;
    int8_t   dir_      = 1;      // +1 turns left, -1 right
    bool     cleared_  = false;
    bool     candidate_ = false;
};

}  // namespace linefollow
