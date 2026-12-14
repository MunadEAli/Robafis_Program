#pragma once
// ALIGN: after the scan has found a cube, put the gripper level with it. Pure logic, no Arduino:
// tested on the PC by test/test_align. hw_robot uses it when the cube scan stops at a cube.
//
// Why: the middle of the gripper jaws is cfg::GRIP_BEHIND_US_CM behind the ultrasonic (8 cm, Munad,
// 9 Dec 2026), and the robot only knows "cube" once the cube has passed (3 empty readings after its
// last echo). On 9 Dec the cube's middle was then 5-12 cm behind the ultrasonic, and the robot rolled
// on after the motors were cut. Stopping at that moment left the gripper anywhere from on the cube
// to past it.
//
// How: the cube's middle is known as a distance driven (encoders), so the gripper is level with it
// when the robot has driven to
//     target = cube middle + gripper distance behind the ultrasonic
//   1. SETTLE: power off; wait until the robot has stopped rolling (moved less than stillCm in stillMs).
//   2. Close enough (|target - position| <= toleranceCm)? DONE.
//   3. MOVE towards the target, both wheels the same, forward or back: movePwm, then slowPwm for the
//      last slowZoneCm, and cut the power when the robot is "coast" short of the target, since it
//      rolls on about that much. Back to 1. Every cut happens at the same slow speed, so the coast is
//      about the same each time: it is learned from each move (how far the robot rolled after the cut).
// Any position along one axis works: the "Cm" settings are then in that unit. hw_robot also uses it
// in DEGREES to turn the robot on the spot back to the line's direction (position = heading).
// Safety: at most maxMoves moves, timeoutMs in all, and never a target more than maxCm away. If the
// robot does not move (PWM too low for the motors, or stuck), the PWM goes up by boostPwm every
// stallMs, up to maxPwm.

#include <stdint.h>

namespace align {

enum class State : uint8_t { Idle, Settle, Move, Done, Failed };
enum class Why : uint8_t { None, Lined, TooFar, TooManyMoves, Timeout };

struct Params {
    float    toleranceCm = 0.5f;    // close enough
    int16_t  movePwm     = 90;      // PWM request for a move (+ forward / - back, both wheels)...
    int16_t  slowPwm     = 50;      // ...and for its last slowZoneCm
    float    slowZoneCm  = 2.0f;
    float    coastCm     = 0.3f;    // first guess of how far it rolls on after a cut (then learned)
    float    minMoveCm   = 0.1f;    // a move goes at least this far before the cut
    int16_t  boostPwm    = 20;      // added when the robot does not move for stallMs
    int16_t  maxPwm      = 170;
    uint16_t stallMs     = 400;
    float    stillCm     = 0.05f;   // moved less than this in stillMs: the robot has stopped
    uint16_t stillMs     = 150;
    uint8_t  maxMoves    = 5;
    uint16_t timeoutMs   = 6000;
    float    maxCm       = 12.0f;   // a target farther than this is a mistake: don't go
};

class Aligner {
public:
    Aligner() = default;
    explicit Aligner(const Params& p) : p_(p) {}

    void setParams(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }

    // Starts with the power off (the robot may still be rolling). targetCm and posCm: distance
    // driven, cm, + = forward.
    void start(float targetCm, float posCm, uint32_t now) {
        target_   = targetCm;
        pos_      = posCm;
        startMs_  = now;
        moves_    = 0;
        boost_    = 0;
        lastPwm_  = 0;
        coast_    = p_.coastCm;
        fromMove_ = false;
        why_      = Why::None;
        if (absf(targetCm - posCm) > p_.maxCm) {
            finish(State::Failed, Why::TooFar);
            return;
        }
        settle(posCm, now);
    }

    // Every few ms with the robot's position. Returns the PWM request for BOTH wheels (+ = forward);
    // 0 = power off.
    int16_t update(float posCm, uint32_t now) {
        pos_ = posCm;
        if (active() && now - startMs_ >= p_.timeoutMs) finish(State::Failed, Why::Timeout);
        if (state_ == State::Settle) {
            if (absf(posCm - stillPos_) > p_.stillCm) {          // still rolling
                stillPos_   = posCm;
                stillSince_ = now;
            } else if (now - stillSince_ >= p_.stillMs) {        // stopped: where are we?
                judge(posCm, now);
            }
        } else if (state_ == State::Move) {
            const float left = (target_ - posCm) * dir_;         // still to go, this move's way
            if (left <= cutLeft_) {                              // cut: it rolls on to about the target
                cutPos_   = posCm;
                fromMove_ = true;
                settle(posCm, now);
            } else {
                if (absf(posCm - progPos_) > p_.stillCm) {       // moving: fine
                    progPos_ = posCm;
                    progMs_  = now;
                } else if (now - progMs_ >= p_.stallMs) {        // not moving: more power
                    boost_ += p_.boostPwm;
                    progMs_ = now;
                }
                int16_t want = (left > p_.slowZoneCm ? p_.movePwm : p_.slowPwm) + boost_;
                if (want > p_.maxPwm) want = p_.maxPwm;
                lastPwm_ = want;
                request_ = static_cast<int16_t>(dir_ * want);
            }
        }
        return request_;
    }

    State   state() const { return state_; }
    Why     why() const { return why_; }
    bool    active() const { return state_ == State::Settle || state_ == State::Move; }
    float   target() const { return target_; }
    float   error() const { return target_ - pos_; }   // cm still to go, + = forward
    uint8_t moves() const { return moves_; }
    float   coast() const { return coast_; }           // learned roll-on after a cut, cm
    int16_t pwm() const { return lastPwm_; }           // last PWM asked for (with any boost)

private:
    static float absf(float v) { return v < 0.0f ? -v : v; }

    void settle(float posCm, uint32_t now) {
        state_      = State::Settle;
        request_    = 0;
        stillPos_   = posCm;
        stillSince_ = now;
    }

    // The robot stands still: learn the coast of the last move, then done or move again.
    void judge(float posCm, uint32_t now) {
        if (fromMove_) {
            const float rolled = (posCm - cutPos_) * dir_;
            coast_    = 0.5f * (coast_ + (rolled > 0.0f ? rolled : 0.0f));
            fromMove_ = false;
        }
        const float err = target_ - posCm;
        if (absf(err) <= p_.toleranceCm) {
            finish(State::Done, Why::Lined);
            return;
        }
        if (moves_ >= p_.maxMoves) {
            finish(State::Failed, Why::TooManyMoves);
            return;
        }
        dir_ = err > 0.0f ? 1 : -1;
        // Cut "coast" before the target, but always go at least minMoveCm (a coast guess bigger
        // than the error would otherwise cut at once, and the robot would never move).
        cutLeft_ = coast_;
        if (cutLeft_ > absf(err) - p_.minMoveCm) cutLeft_ = absf(err) - p_.minMoveCm;
        progPos_ = posCm;
        progMs_  = now;
        ++moves_;
        state_   = State::Move;
        int16_t want = (absf(err) > p_.slowZoneCm ? p_.movePwm : p_.slowPwm) + boost_;
        if (want > p_.maxPwm) want = p_.maxPwm;
        lastPwm_ = want;
        request_ = static_cast<int16_t>(dir_ * want);
    }

    void finish(State s, Why w) {
        state_   = s;
        why_     = w;
        request_ = 0;
    }

    Params   p_{};
    State    state_      = State::Idle;
    Why      why_        = Why::None;
    float    target_     = 0.0f;
    float    pos_        = 0.0f;
    uint32_t startMs_    = 0;
    uint8_t  moves_      = 0;
    int16_t  boost_      = 0;      // extra PWM after stalls (kept for later moves)
    int16_t  lastPwm_    = 0;
    int16_t  request_    = 0;
    int8_t   dir_        = 1;
    float    cutLeft_    = 0.0f;   // cut the power when this much is left
    float    coast_      = 0.0f;
    float    cutPos_     = 0.0f;
    bool     fromMove_   = false;  // settling after a move (learn the coast), not after following
    float    stillPos_   = 0.0f;
    uint32_t stillSince_ = 0;
    float    progPos_    = 0.0f;   // last position where the robot was seen moving
    uint32_t progMs_     = 0;
};

}  // namespace align
