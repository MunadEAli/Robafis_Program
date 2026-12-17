#pragma once
// Line following on ONE EDGE of the 1 cm line. Pure logic, no Arduino: tested on the PC by
// test/test_line_follow. The desk program hw_robot (key g) runs it on the robot.
//
// Why an edge: the line follower's two eyes are closer together than the line is wide (both
// read black when centred, desk test 1 Dec 2026). Riding one edge, one eye sees black and the
// other white, and every reading then says which way to steer.
//
// Places across the line, for the edge with the line under the LEFT eye ("in" eye = left,
// "out" eye = right), going from the robot's own side (near) to the far side:
//
//   in  out
//   W   W    OFF_NEAR   off the line on our side      -> turn towards the line (soft)
//   B   W    ON_EDGE    the target                    -> straight
//   B   B    ON_LINE    too far onto the line         -> turn back (soft)
//   W   B    CROSSED    went over the line            -> turn back (hard)
//   W   W    OFF_FAR    past the line on the far side -> turn back (hard)
//
// W W is either OFF_NEAR or OFF_FAR: the last reading tells them apart (the plan's "only the
// history tells them apart"). For the other edge, swap left and right.
//
// EYES WIDER THAN THE LINE (Params::eyesWide; Munad's robot, 4 Dec 2026: with the line between
// the eyes both read white). Then "in eye black" is a band as wide as the line, and W W is
// either "slid off the line's outer edge" or "the line is between the eyes". The in eye rides
// the line's OUTER edge (the edge away from the other eye) in a small zig-zag:
//   in  out
//   B   W    ON_EDGE    in eye on the line            -> turn towards the out eye's side (soft)
//   W   W    OFF_NEAR   slid off the outer edge       -> turn towards the in eye's side (soft)
//   W   B    CROSSED    out eye found the line        -> turn towards the out eye's side (hard)
//   W   W    OFF_FAR    after CROSSED                 -> the same, hard
//   B   B    ON_LINE    cannot be a 1 cm line         -> stop after blackMs
// If W W was guessed wrong (the line was between the eyes), turning towards the in eye's side
// brings the line under the out eye: CROSSED, and the robot turns back hard. Every wrong guess
// is caught by the other eye. (The opposite zig-zag, on the inner edge, lost the line in all
// three runs on 4 Dec: sliding off the outer edge then turned the robot away from the line.)
//
// SMOOTHNESS (8 Dec 2026). The zig-zag's size is set by the soft correction: the line follower is
// 12 cm ahead of the wheels, so even a small turn swings it fast across the 1 cm line. A
// simulation of this robot (two point eyes, 80-150 ms motor lag, starts up to 8 deg crooked, one
// wheel 15 % weak) gave, for the turning back and forth (rms turn rate):
//   soft 35 / hard 70 (until 8 Dec)          15 deg/s
//   soft 10 / hard 50                         8 deg/s, 40 crossings (too weak for the weak wheel)
//   soft 10 / hard 50 + learned bias          4 deg/s, 2 crossings      <- chosen
// A correction that starts small and grows with time was tried too: worse (it comes late, so
// the swings get bigger). The learned bias (biasPwmPerS, at most biasMaxPwm) grows while the
// robot spends more time off the edge than on it, so it takes over a steady drift (a weaker
// wheel, a robot not square to the line) and the small soft correction only has to handle the
// wobble. But soft 10 + bias lost the line in 12 of 150 simulated starts (put down 4-8 deg
// crooked AND drifting 10 %): the bias starts at 0 and 10 PWM is too weak to come back within
// lostMs. So a RESCUE: white on our side for rescueMs (200 ms; a normal wobble lasts ~100 ms)
// makes the correction rescuePwm (25). With it: 0 of 150 lost, still about 3x smoother than
// 35/70 (rms turn rate 4.8 deg/s); with 150 ms motors and starts up to 12 deg: 0 lost, 7 deg/s.
// Re-run with Munad's measured robot (8 Dec: sensor 12 cm ahead and 1.3 cm right, eyes ~1 cm
// apart, 6 cm wheels, 13 cm wheel base, right wheel 14 % weak and its tyre 3 % small, with the
// real wheel speed control and whole encoder pulses; 320 runs per line):
//                                        turn     lost (starts up to 10 / 20 deg crooked)
//   soft 35 / hard 70                    22 deg/s   0 / 0
//   soft 20 + bias + rescue              13 deg/s   0 / 10
//   soft 10 + bias + rescue 200->25       7 deg/s   2 / 16  (crooked AWAY from the line on the
//                                                            side the robot drifts to)
//   the same + rescue2Ms 400 -> hard      7 deg/s   0 / 0   <- chosen
//   the same, wheel speed control off     9 deg/s   0 / 10, front swing 3x bigger
// Sensor 1.3 cm to the side: no difference. Left or right eye: no difference. Sensor 9 cm ahead:
// 8 deg/s, 14 or 17.5 cm: 6.5 deg/s. Speed 100-140: no difference in smoothness.
//
// The start sweep is measured with the heading (Params::sweepDeg > 0, + = left) when there is
// an IMU, otherwise with the wheel pulses.
//
// Start (SEARCH): spin slowly left one sweep, right two sweeps, left one sweep (back to the
// middle) until exactly one eye sees black - the wanted eye, if Params::wantEdge names one (the
// sweep then carries on over the line until that eye is the black one). That edge is then
// followed (FOLLOW) for runMs.
//
// Not wandering around the arena: the run ends with a stop if
//   - both eyes see white for lostMs     (LINE_LOST)
//   - both eyes see black for blackMs    (BLACK_TOO_LONG: a crossing line or the boundary)
//   - the heading turns more than maxTurnDeg from where following began (TURNED_TOO_MUCH;
//     the colony line is straight)
//   - the search finds nothing           (NO_LINE_FOUND)

#include <math.h>
#include <stdint.h>

namespace linefollow {

struct Eyes {               // what each eye sees, by the robot's own left and right
    bool leftBlack;
    bool rightBlack;
};

struct Wheels {             // requested PWM per wheel, + = this wheel rolls the robot forward
    int16_t left;
    int16_t right;
};

enum class Phase : uint8_t { Idle, Search, Follow, Ended };
enum class Result : uint8_t { None, TimeUp, NoLine, Lost, OnBlack, TurnedTooMuch, Stopped };
enum class Edge : uint8_t { None, LineUnderLeftEye, LineUnderRightEye };
enum class Place : uint8_t { OffNear, OnEdge, OnLine, Crossed, OffFar };
constexpr uint8_t PLACES = 5;

struct Params {
    Edge     wantEdge = Edge::None;   // the edge to ride; None = whichever the search finds first
    bool     eyesWide = false;        // the eyes are farther apart than the line is wide
    int16_t  searchPwm;     // wheel PWM while spinning to find the line
    float    sweepDeg = 0.0f;   // one sweep, in degrees of heading; 0 = use sweepPulses instead
    int32_t  sweepPulses;   // one sweep, in wheel pulses (average of both wheels)
    int16_t  basePwm;       // both wheels when on the edge
    int16_t  softPwm;       // taken from one wheel and given to the other: small correction
    int16_t  hardPwm;       // the same after crossing the line
    uint32_t runMs;         // follow this long, then stop
    uint32_t lostMs;        // both eyes white this long: stop
    uint32_t blackMs;       // both eyes black this long: stop
    float    maxTurnDeg;    // largest heading change allowed while following; 0 = not checked
    // Learned bias towards the "in" eye's side, added to the soft correction (on the edge and just
    // off it): +biasPwmPerS per second off the edge, -biasPwmPerS per second on or past the line,
    // at most +-biasMaxPwm. edgeBiasWeight scales that rate while the target eye sees the stripe.
    // 0 biasPwmPerS disables bias. Starts at 0 on every run.
    float    biasPwmPerS    = 0.0f;
    int16_t  biasMaxPwm     = 0;
    float    edgeBiasWeight = 1.0f;
    // Rescue: off the edge (white, our side) for rescueMs or longer, the soft correction becomes
    // rescuePwm - the robot is drifting away, not just wobbling. 0 = no rescue.
    uint32_t rescueMs    = 0;
    int16_t  rescuePwm   = 0;
    // Second stage: still off the edge after rescue2Ms, the correction becomes hardPwm. 0 = none.
    uint32_t rescue2Ms   = 0;
    // Optional spin-stop confirmation hold on acquisition, bounded local search, and softer
    // steady-state corrections after tracking without a recovery. Zero disables each feature.
    uint16_t seekMs          = 0;
    uint16_t seekHoldMs      = 0;
    uint16_t settleMs        = 0;
    int16_t  settledSoftPwm  = 0;
    // Smart start sweep: gentler creep speed once either sensor spots the stripe, active
    // reverse-braking on stripe hit/overshoot, and logged-angle homing back to the stripe.
    int16_t  finePwm         = 0;     // 0 = disabled (legacy sweep behaviour)
    int16_t  brakePwm        = 0;     // active reverse-brake PWM cap (0 = passive coast only)
    uint16_t brakeMs         = 0;     // duration of active reverse-brake pulse, ms
    uint16_t searchTimeoutMs = 0;     // overall search timeout, ms (0 = none)
    float    eyeGapDeg       = 5.0f;  // angular spacing between left and right sensors
};

constexpr int16_t PWM_LIMIT = 255;

class Follower {
public:
    Follower() = default;
    explicit Follower(const Params& p) : p_(p) {}

    void setParams(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }

    // Learned bias now (PWM towards the "in" eye's side), for reports.
    float bias() const { return bias_; }

    // Begins the search. enc* = the wheels' encoder counts now (any sign convention);
    // headingDeg = the heading now (+ = left), used when Params::sweepDeg > 0.
    void start(uint32_t now, int32_t encLeft, int32_t encRight, float headingDeg = 0.0f) {
        markHeading_ = headingDeg;
        phase_       = Phase::Search;
        result_      = Result::None;
        edge_        = Edge::None;
        place_       = Place::OffNear;
        near_        = true;
        sweep_         = 0;
        seekingEdge_   = false;
        spinDir_       = 0;
        seenLeft_      = false;
        seenRight_     = false;
        leftHeading_   = headingDeg;
        rightHeading_  = headingDeg;
        hasTarget_     = false;
        targetHeading_ = headingDeg;
        homeDir_       = 0;
        markLeft_      = encLeft;
        markRight_   = encRight;
        haveRaw_     = false;
        bias_        = 0.0f;
        followStart_ = placeSince_ = last_ = endedAt_ = lastSteer_ = now;
        for (uint8_t i = 0; i < PLACES; ++i) msIn_[i] = 0;
    }

    // Begins following at once, without the search: the robot is on that edge of the stripe, or just
    // beside it on the white side. farSide: the line is past the "in" eye instead (between the eyes), turn back hard.
    void startOn(uint32_t now, Edge edge, float headingDeg = 0.0f, bool farSide = false) {
        start(now, 0, 0, headingDeg);
        edge_         = edge;
        phase_        = Phase::Follow;
        place_        = farSide ? Place::OffFar : Place::OnEdge;
        near_         = !farSide;
        lastRecovery_ = now;
        headingStart_ = headingDeg;
    }

    // A stop from outside (key, phone, HMI).
    void stop(uint32_t now) {
        if (phase_ == Phase::Follow) account(now);
        if (active()) end(now, Result::Stopped);
    }

    // Call every few ms. Returns the wheel PWM to apply ({0, 0} once the run has ended).
    Wheels update(uint32_t now, Eyes raw, int32_t encLeft, int32_t encRight, float headingDeg = 0.0f) {
        // Two-sample debounce: a reading counts once two in a row agree.
        if (!haveRaw_) {
            eyes_    = raw;
            haveRaw_ = true;
        } else if (raw.leftBlack == lastRaw_.leftBlack && raw.rightBlack == lastRaw_.rightBlack) {
            eyes_ = raw;
        }
        lastRaw_ = raw;

        if (phase_ == Phase::Search) return search(now, encLeft, encRight, headingDeg);
        if (phase_ == Phase::Follow) return follow(now, headingDeg);
        return Wheels{0, 0};
    }

    bool     active() const { return phase_ == Phase::Search || phase_ == Phase::Follow; }
    Phase    phase() const { return phase_; }
    Result   result() const { return result_; }
    Edge     edge() const { return edge_; }
    Place    place() const { return place_; }
    Eyes     eyes() const { return eyes_; }      // the debounced reading
    // Time spent in each place while following, and the total (until now, or until the end).
    uint32_t msIn(Place p) const { return msIn_[static_cast<uint8_t>(p)]; }
    uint32_t followMs() const {
        if (edge_ == Edge::None) return 0;
        return (phase_ == Phase::Ended ? endedAt_ : last_) - followStart_;
    }

private:
    static int32_t abs32(int32_t v) { return v < 0 ? -v : v; }
    static int16_t clampPwm(int32_t v) {
        return static_cast<int16_t>(v > PWM_LIMIT ? PWM_LIMIT : (v < -PWM_LIMIT ? -PWM_LIMIT : v));
    }

    void end(uint32_t now, Result r) {
        phase_   = Phase::Ended;
        result_  = r;
        endedAt_ = now;
    }

    void account(uint32_t now) {
        msIn_[static_cast<uint8_t>(place_)] += now - last_;
        last_ = now;
    }

    static Wheels spinWheels(int8_t dir, int16_t speed) {
        // dir > 0 = spin left (-speed, +speed); dir < 0 = spin right (+speed, -speed).
        return dir > 0 ? Wheels{static_cast<int16_t>(-speed), speed}
                       : Wheels{speed, static_cast<int16_t>(-speed)};
    }

    Wheels beginFollow(uint32_t now, Edge edge, float headingDeg) {
        edge_         = edge;
        phase_        = Phase::Follow;
        place_        = Place::OnEdge;
        near_         = true;
        followStart_  = placeSince_ = last_ = lastSteer_ = lastRecovery_ = now;
        headingStart_ = headingDeg;
        return follow(now, headingDeg);
    }

    Wheels search(uint32_t now, int32_t encLeft, int32_t encRight, float headingDeg) {
        if (p_.searchTimeoutMs && now - followStart_ >= p_.searchTimeoutMs) {
            end(now, Result::NoLine);
            return {0, 0};
        }
        if (p_.seekMs && (now - followStart_ >= p_.seekMs ||
            (eyes_.leftBlack && eyes_.rightBlack))) {
            end(now, Result::NoLine);
            return {0, 0};
        }

        const Edge seen = eyes_.leftBlack == eyes_.rightBlack ? Edge::None            // no edge
                        : eyes_.leftBlack ? Edge::LineUnderLeftEye : Edge::LineUnderRightEye;
        const bool isTarget = (seen != Edge::None && (p_.wantEdge == Edge::None || p_.wantEdge == seen));
        const bool wantLeft = (p_.wantEdge != Edge::LineUnderRightEye);
        const Edge wanted   = (p_.wantEdge == Edge::None) ? Edge::LineUnderLeftEye : p_.wantEdge;

        // Record gyro angles whenever either sensor sees the black stripe.
        if (p_.finePwm > 0) {
            if (eyes_.leftBlack) {
                seenLeft_    = true;
                leftHeading_ = headingDeg;
            }
            if (eyes_.rightBlack) {
                seenRight_    = true;
                rightHeading_ = headingDeg;
            }
            if (isTarget || (eyes_.leftBlack && eyes_.rightBlack)) {
                hasTarget_     = true;
                targetHeading_ = headingDeg;
            } else if (seen != Edge::None) {
                hasTarget_     = true;
                targetHeading_ = wantLeft ? (headingDeg - p_.eyeGapDeg) : (headingDeg + p_.eyeGapDeg);
                homeDir_       = wantLeft ? -1 : 1;
            }
        }

        if (isTarget) {
            // Optional stationary hold only when seekHoldMs is enabled (0 for immediate handoff).
            if (p_.seekHoldMs) {
                if (!seekingEdge_) { seekingEdge_ = true; edgeSince_ = now; }
                if (now - edgeSince_ < p_.seekHoldMs ||
                    lastRaw_.leftBlack != eyes_.leftBlack || lastRaw_.rightBlack != eyes_.rightBlack) {
                    spinDir_ = 0;
                    return {0, 0};
                }
            }
            return beginFollow(now, seen, headingDeg);
        }
        seekingEdge_ = false;

        // If both sensors have seen the stripe during the sweep, we know the line's gyro angle:
        // once pointed within +-2 deg of the logged wanted-eye heading, start forward line following!
        if (p_.finePwm > 0 && hasTarget_) {
            if (p_.sweepDeg > 0.0f) {
                const float aim = (seenLeft_ && seenRight_)
                    ? (wantLeft ? leftHeading_ : rightHeading_)
                    : targetHeading_;
                const float err = aim - headingDeg;
                if (seenLeft_ && seenRight_ && fabsf(err) <= 2.0f) {
                    return beginFollow(now, wanted, headingDeg);
                }
                const int8_t dir = err >= 0.0f ? 1 : -1;
                spinDir_ = dir;
                return spinWheels(dir, p_.finePwm);
            }
            const int8_t dir = homeDir_ != 0 ? homeDir_ : (spinDir_ != 0 ? spinDir_ : 1);
            spinDir_ = dir;
            return spinWheels(dir, p_.finePwm);
        }

        if (p_.seekMs) {
            // Fixed origin, so coasting on reversal cannot accumulate across sweeps.
            // Encoder signs may be raw, so use magnitude only for the backup limit.
            const int32_t travel = (abs32(encLeft - markLeft_) + abs32(encRight - markRight_)) / 2;
            if (travel > 2 * p_.sweepPulses) {
                end(now, Result::NoLine);
                return {0, 0};
            }
            const float angle = headingDeg - markHeading_;
            const bool reached = p_.sweepDeg > 0.0f
                ? (sweep_ == 0 ? angle >= p_.sweepDeg :
                   sweep_ == 1 ? angle <= -p_.sweepDeg : angle >= 0.0f)
                : (sweep_ == 0 ? travel >= p_.sweepPulses :
                   sweep_ == 1 ? travel <= 2 :
                   sweep_ == 2 ? travel >= p_.sweepPulses : travel <= 2);
            const uint8_t legs = p_.sweepDeg > 0.0f ? 3 : 4;
            if (reached && ++sweep_ >= legs) {
                end(now, Result::NoLine);
                return {0, 0};
            }
            const bool right = sweep_ == 1 || (legs == 4 && sweep_ == 2);
            const int8_t dir = right ? -1 : 1;
            spinDir_ = dir;
            return spinWheels(dir, p_.searchPwm);
        }
        // Sweeps: left 1, right 2, left 1 (back to where it started). Then give up.
        const float factor = (sweep_ == 1) ? 2.0f : 1.0f;
        bool done;
        if (p_.sweepDeg > 0.0f) {      // heading: + = left; count only turning the right way
            const float turned = (sweep_ == 1) ? markHeading_ - headingDeg : headingDeg - markHeading_;
            done = turned >= factor * p_.sweepDeg;
        } else {
            const int32_t moved = (abs32(encLeft - markLeft_) + abs32(encRight - markRight_)) / 2;
            done = moved >= static_cast<int32_t>(factor) * p_.sweepPulses;
        }
        if (done) {
            if (++sweep_ >= 3) {
                end(now, Result::NoLine);
                return Wheels{0, 0};
            }
            markLeft_    = encLeft;
            markRight_   = encRight;
            markHeading_ = headingDeg;
        }
        const int8_t dir = (sweep_ == 1) ? -1 : 1;
        spinDir_ = dir;
        return spinWheels(dir, p_.searchPwm);
    }

    Place classify() const {
        const bool leftIsIn = (edge_ == Edge::LineUnderLeftEye);
        const bool in  = leftIsIn ? eyes_.leftBlack : eyes_.rightBlack;
        const bool out = leftIsIn ? eyes_.rightBlack : eyes_.leftBlack;
        if (in && !out) return Place::OnEdge;
        if (in && out)  return Place::OnLine;
        if (out)        return Place::Crossed;
        return near_ ? Place::OffNear : Place::OffFar;
    }

    Wheels follow(uint32_t now, float headingDeg) {
        account(now);                                   // time in the previous place
        const Place pl = classify();
        if (pl != place_) {
            place_      = pl;
            placeSince_ = now;
        }
        if (pl == Place::OnEdge || pl == Place::OnLine) near_ = true;
        else if (pl == Place::Crossed)                  near_ = false;

        const bool white = (pl == Place::OffNear || pl == Place::OffFar);
        if (now - followStart_ >= p_.runMs)                         { end(now, Result::TimeUp);  return Wheels{0, 0}; }
        if (white && now - placeSince_ >= p_.lostMs)                { end(now, Result::Lost);    return Wheels{0, 0}; }
        if (pl == Place::OnLine && now - placeSince_ >= p_.blackMs) { end(now, Result::OnBlack); return Wheels{0, 0}; }
        if (p_.maxTurnDeg > 0.0f && fabsf(headingDeg - headingStart_) > p_.maxTurnDeg) {
            end(now, Result::TurnedTooMuch);
            return Wheels{0, 0};
        }

        // Learned bias: follows the imbalance between "too far out" (white near the edge) and
        // "too far in" (edge, on the line, crossed).
        if (p_.biasPwmPerS > 0.0f) {
            const float dt = static_cast<float>(now - lastSteer_) / 1000.0f;
            float direction = pl == Place::OffNear ? 1.0f : -1.0f;
            if (pl == Place::OnEdge) direction *= p_.edgeBiasWeight;
            bias_ += direction * p_.biasPwmPerS * dt;
            if (bias_ >  p_.biasMaxPwm) bias_ =  p_.biasMaxPwm;
            if (bias_ < -p_.biasMaxPwm) bias_ = -p_.biasMaxPwm;
        }
        lastSteer_ = now;
        // Rescue: white on our side for a long time = drifting away, not wobbling. Never weaker.
        const uint32_t offFor = (pl == Place::OffNear) ? now - placeSince_ : 0;
        int32_t soft = p_.softPwm;
        if (p_.rescueMs > 0 && offFor >= p_.rescueMs && p_.rescuePwm > soft) soft = p_.rescuePwm;
        if (p_.rescue2Ms > 0 && offFor >= p_.rescue2Ms && p_.hardPwm > soft) soft = p_.hardPwm;

        // Keep full steering during acquisition and recovery. Only soften the normal
        // alternation between the edge and nearby white, leaving the learned trim intact.
        if (pl == Place::Crossed || pl == Place::OffFar || pl == Place::OnLine || soft > p_.softPwm) {
            lastRecovery_ = now;
        } else if (p_.settleMs && now - lastRecovery_ >= p_.settleMs &&
                   p_.settledSoftPwm > 0 && p_.settledSoftPwm < soft) {
            soft = p_.settledSoftPwm;
        }

        // How hard to turn towards the "in" eye's side (negative = towards the other side).
        int32_t turnIn = 0;
        switch (pl) {
            case Place::OffNear: turnIn = soft;                    break;
            case Place::OnEdge:  turnIn = p_.eyesWide ? -soft : 0; break;
            case Place::OnLine:  turnIn = -soft;                   break;
            case Place::Crossed:
            case Place::OffFar:  turnIn = -p_.hardPwm;             break;
        }
        if (pl == Place::OffNear || pl == Place::OnEdge) {
            turnIn += static_cast<int32_t>(bias_ >= 0.0f ? bias_ + 0.5f : bias_ - 0.5f);
        }
        // Turning left = left wheel slower, right wheel faster.
        const int32_t towardsLeft = (edge_ == Edge::LineUnderLeftEye) ? turnIn : -turnIn;
        return Wheels{clampPwm(p_.basePwm - towardsLeft), clampPwm(p_.basePwm + towardsLeft)};
    }

    Params   p_{};
    Phase    phase_ = Phase::Idle;
    Result   result_ = Result::None;
    Edge     edge_ = Edge::None;
    Place    place_ = Place::OffNear;
    bool     near_ = true;
    uint8_t  sweep_ = 0;
    int32_t  markLeft_ = 0, markRight_ = 0;
    bool     seekingEdge_ = false;
    uint32_t edgeSince_ = 0;
    int8_t   spinDir_ = 0;
    bool     seenLeft_ = false;
    bool     seenRight_ = false;
    float    leftHeading_ = 0.0f;
    float    rightHeading_ = 0.0f;
    bool     hasTarget_ = false;
    float    targetHeading_ = 0.0f;
    int8_t   homeDir_ = 0;
    bool     haveRaw_ = false;
    Eyes     eyes_{false, false};
    Eyes     lastRaw_{false, false};
    uint32_t followStart_ = 0, placeSince_ = 0, last_ = 0, endedAt_ = 0;
    float    headingStart_ = 0.0f;
    float    markHeading_ = 0.0f;
    float    bias_ = 0.0f;              // learned steady correction towards the "in" eye, PWM
    uint32_t lastSteer_ = 0, lastRecovery_ = 0;
    uint32_t msIn_[PLACES] = {0, 0, 0, 0, 0};
};

}  // namespace linefollow
