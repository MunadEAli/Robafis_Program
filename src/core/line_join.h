#pragma once
// START MOVE: from inside the colony, facing the colony line, onto the line facing +x.
// Pure logic, no Arduino: tested on the PC by test/test_line_join.
//   DRIVE  straight ahead (heading held) until a line sensor sees the line
//   ARC    forward and turning right together: a quarter circle of cfg::JOIN_RADIUS_CM, so the 90 deg
//          are done when the middle of the axle reaches the line. The heading follows the distance
//          driven; what is left at the end of the arc is turned on the spot
//   SETTLE the turn stops early, by the angle the robot still rolls on (turn rate x cfg::JOIN_ROLL_S).
//          It stands still; if the left eye has not seen the stripe yet, it turns slowly on the spot
//          until it does. It does not move along the line here
//   BACK   backs up cfg::JOIN_BACK_CM along the line, counted by the wheel encoders from where it stood
//          still, speeding up and slowing down gently, so that the ultrasonic is before the middle
//          pick-up area again. Then stands still for a moment
// The other way (Way::Spot), which needs less room along the line:
//   DRIVE  as above
//   AXLE   straight on until the middle of the axle is on the line, then stands still for a moment
//   SPIN   turns right on the spot, then SETTLE as above. No backing up.
//          The front swings over the pick-up area in front of the start position.
// Line following takes over from there: at once if the left eye has seen the stripe (onStripe()),
// with its search if not.
// The colony's zones have black borders ~10 cm before the line: black counts only after JOIN_MIN_CM.
#include "config.h"
#include "core/line_follow.h"

namespace linefollow {

class LineJoin {
public:
    enum class State : uint8_t { Idle, Drive, Arc, Axle, Spin, Settle, Back, Done, Failed };
    enum class Way : uint8_t { Arc, Spot };
    enum class Why : uint8_t { None, NoLine, Stuck, NotTurning, Gyro };

    State state() const { return state_; }
    Why   why() const { return why_; }
    bool  active() const { return state_ != State::Idle && state_ != State::Done && state_ != State::Failed; }
    void  cancel() { state_ = State::Idle; }
    bool  onStripe() const { return edge_ && !wrongSide_; }                   // on the stripe's edge, or just beside it on the right side
    float lineAt() const { return lineAt_; }                                  // cm driven when the line was seen
    float turned(float heading) const { return heading0_ - heading; }         // deg, + = right
    float driven(float dist) const { return dist - dist0_; }

    // dist: cm driven (mean of both wheels, + = forward). heading: deg, + = left.
    void start(uint32_t now, float dist, float heading, Way way = Way::Arc) {
        way_      = way;
        wrongSide_ = false;
        stopped_  = false;
        creeping_ = false;
        looked_   = false;
        state_    = State::Drive;
        why_      = Why::None;
        since_    = now;
        dist0_    = dist;
        heading0_ = heading;
        lineAt_   = 0.0f;
        seen_     = false;
        edge_     = false;
        aim_      = 90.0f;
        rate_     = 0.0f;
    }

    // headingOk = false: the gyro it steers by has stopped answering.
    Wheels update(uint32_t now, float dist, float heading, bool headingOk, Eyes eyes) {
        if (!active()) return {0, 0};
        if (!headingOk) return fail(Why::Gyro);
        const float d = driven(dist);
        if (state_ == State::Drive) {
            if (now - since_ >= cfg::JOIN_STUCK_MS && d < 1.0f) return fail(Why::Stuck);
            const bool black = d >= cfg::JOIN_MIN_CM && (eyes.leftBlack || eyes.rightBlack);
            if (black && seen_) {
                state_  = way_ == Way::Spot ? State::Axle : State::Arc;
                since_  = now;
                lineAt_ = d;
                seen_   = false;
                rateAt_ = now;
                rateFrom_ = turned(heading);
            } else {
                seen_ = black;
                if (d >= cfg::JOIN_MAX_CM) return fail(Why::NoLine);
                return steer(cfg::JOIN_PWM, cfg::JOIN_PWM, heading0_ - heading);
            }
        }
        const float done  = turned(heading);
        if (now - rateAt_ >= cfg::JOIN_RATE_MS) {   // deg/s to the right, smoothed
            rate_    += 0.5f * ((done - rateFrom_) * 1000.0f / static_cast<float>(now - rateAt_) - rate_);
            rateAt_   = now;
            rateFrom_ = done;
        }
        if (state_ == State::Axle) {
            if (!stopped_ && now - since_ >= cfg::JOIN_ARC_MAX_MS) return fail(Why::Stuck);
            if (!stopped_ && d - lineAt_ < cfg::JOIN_AXLE_CM - cfg::JOIN_ROLL_CM)
                return steer(cfg::JOIN_PWM, cfg::JOIN_PWM, heading0_ - heading);
            if (standing(now)) return {0, 0};
            state_ = State::Spin;
            since_ = now;
        }
        if (state_ == State::Back) {
            // Both eyes white after the right eye alone was on black: the robot is left of the stripe.
            if (eyes.leftBlack || eyes.rightBlack) { rightLast_ = !eyes.leftBlack; wrongSide_ = false; }
            else wrongSide_ = rightLast_;
            if (!stopped_ && now - since_ >= cfg::JOIN_ARC_MAX_MS) return fail(Why::Stuck);
            const float left = cfg::JOIN_BACK_CM - (backFrom_ - d);
            if (!stopped_ && left > cfg::JOIN_BACK_STOP_CM) {
                float p = cfg::JOIN_BACK_SLOW_PWM + cfg::JOIN_BACK_PWM_PER_MS * static_cast<float>(now - since_);
                const float end = cfg::JOIN_BACK_SLOW_PWM + cfg::JOIN_BACK_PWM_PER_CM * left;
                if (p > end) p = end;
                if (p > cfg::JOIN_BACK_PWM) p = cfg::JOIN_BACK_PWM;
                return steer(-p, -p, done - aim_);
            }
            if (standing(now)) return {0, 0};
            state_ = State::Done;
            return {0, 0};
        }
        const bool edge = eyes.leftBlack && !eyes.rightBlack && done >= cfg::JOIN_EDGE_DEG;
        if (edge && seen_ && !edge_) {
            edge_ = true;
            aim_  = done + cfg::JOIN_EDGE_IN_DEG;
        }
        seen_ = edge;
        const float ends = done + rate_ * cfg::JOIN_ROLL_S;   // where it would stop turning
        if ((state_ == State::Arc || state_ == State::Spin) && ends >= aim_) {
            state_ = State::Settle;
            since_ = now;
        }
        if (state_ == State::Settle) {
            const bool still = rate_ < cfg::JOIN_STILL_DPS && rate_ > -cfg::JOIN_STILL_DPS;
            if (creeping_) {
                if (edge_ || done >= 90.0f + cfg::JOIN_LOOK_DEG) {
                    creeping_ = false;
                    looked_   = true;
                    since_    = now;
                } else if (now - since_ >= cfg::JOIN_LOOK_MAX_MS) {
                    return fail(Why::NotTurning);
                } else {
                    return {cfg::TURN_SLOW_PWM, static_cast<int16_t>(-cfg::TURN_SLOW_PWM)};
                }
            }
            if (now - since_ < cfg::JOIN_SETTLE_MIN_MS || (!still && now - since_ < cfg::JOIN_SETTLE_MAX_MS)) return {0, 0};
            if (!edge_ && !looked_) {   // the stripe comes from the right: turn on until the left eye sees it
                creeping_ = true;
                since_    = now;
                return {cfg::TURN_SLOW_PWM, static_cast<int16_t>(-cfg::TURN_SLOW_PWM)};
            }
            if (way_ == Way::Spot) {
                state_ = State::Done;
                return {0, 0};
            }
            state_     = State::Back;
            since_     = now;
            backFrom_  = d;
            aim_       = done;   // straight back, the way it points now
            stopped_   = false;
            rightLast_ = false;
            return {0, 0};
        }
        if (now - since_ >= cfg::JOIN_ARC_MAX_MS) return fail(Why::NotTurning);
        if (state_ == State::Spin) return {cfg::TURN_PWM, static_cast<int16_t>(-cfg::TURN_PWM)};
        const float want = (d - lineAt_) / cfg::JOIN_RADIUS_CM * (180.0f / 3.14159265f);
        if (want >= 90.0f) return {cfg::TURN_PWM, static_cast<int16_t>(-cfg::TURN_PWM)};   // the rest on the spot
        const float k = WHEEL_HALF / cfg::JOIN_RADIUS_CM;   // outer (left) wheel faster, inner slower
        return steer(cfg::JOIN_PWM * (1.0f + k), cfg::JOIN_PWM * (1.0f - k), done - want);
    }

private:
    static constexpr float WHEEL_HALF = cfg::WHEEL_BASE_CM / 2.0f;

    // left: how many deg the robot must still turn left to be right.
    static Wheels steer(float l, float r, float left) {
        float c = cfg::JOIN_KP * left;
        if (c >  cfg::JOIN_KP_LIMIT) c =  cfg::JOIN_KP_LIMIT;
        if (c < -cfg::JOIN_KP_LIMIT) c = -cfg::JOIN_KP_LIMIT;
        return {static_cast<int16_t>(l - c), static_cast<int16_t>(r + c)};
    }
    // Stopped at the end of a straight: true until it has stood still for a moment.
    bool standing(uint32_t now) {
        if (!stopped_) {
            stopped_ = true;
            since_   = now;
        }
        return now - since_ < cfg::JOIN_STAND_MS;
    }
    Wheels fail(Why w) {
        state_ = State::Failed;
        why_   = w;
        return {0, 0};
    }

    State    state_    = State::Idle;
    Why      why_      = Why::None;
    uint32_t since_    = 0;
    float    dist0_    = 0.0f;
    float    heading0_ = 0.0f;
    float    lineAt_   = 0.0f;
    bool     seen_     = false;
    bool     edge_     = false;
    Way      way_       = Way::Arc;
    bool     stopped_   = false;
    bool     creeping_  = false;   // settling: turning slowly until the left eye sees the stripe
    bool     looked_    = false;   // ... done that
    bool     rightLast_ = false;   // backing: the last black was under the right eye alone
    bool     wrongSide_ = false;
    float    backFrom_  = 0.0f;
    float    aim_      = 90.0f;   // deg right to point at in the end
    float    rate_     = 0.0f;
    float    rateFrom_ = 0.0f;
    uint32_t rateAt_   = 0;
};

}  // namespace linefollow
