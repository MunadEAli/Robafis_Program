#pragma once
// PLACE: reach out with a cube in the jaws, let it go, come back in.
// Pure logic, no Arduino: tested on the PC by test/test_place. hw_robot drives the arm motor and the
// gripper with what update() returns. Same conventions as src/core/pick.h: positions are encoder
// pulses from the arm's inner end, arm + = OUT, grip + = CLOSE, the arm never goes into its inner end.
//   OUT      arm OUT to outPulses
//   SETTLE   arm stopped for settleMs, so the cube does not swing when it is let go
//   RETRACT  jaws OPEN and, at the same time, arm IN to inPulses (AlHaitham, 17 Dec: fully closed is only just enough to
//            hold a cube, so it is free as soon as they start to open). Once the arm has come in openPulses, or after openMs
//            (never more than they are closed: the caller counts that), the jaws CLOSE again
//   CLOSE    arm in: the jaws finish closing (open, they stand in front of the ultrasonic)
// If the arm gets stuck or takes too long on the way out, the cube is NOT let go: the arm comes back
// in with it, then it is FAILED.

#include <stdint.h>
#include "core/pick.h"   // pick::Out: what the arm and the jaws do

namespace place {

enum class Phase : uint8_t { Idle, Out, Settle, Retract, Close, Done, Failed };
enum class Why : uint8_t { None, Stuck, Timeout, Stopped };

struct Params {
    int16_t  outPwm      = 100;
    int16_t  inPwm       = 100;
    int16_t  gripPwm     = 120;
    long     outPulses   = 746;    // where the cube is let go
    long     inPulses    = 30;     // IN moves stop here: never into the inner end (0)
    uint16_t settleMs    = 300;
    uint16_t closeMs     = 2700;   // the empty jaws, from fully open; less if they did not open that far
    long     openPulses  = 285;    // the jaws stop opening when the arm has come in this far
    int16_t  fastPwm     = 0;      // arm, both ways, except for the last slowPulses; 0 = always outPwm, inPwm
    long     slowPulses  = 100;
    uint8_t  movedPulses = 2;      // moved at least this much: still moving
    uint16_t stuckMs     = 400;    // driven, no move for this long = stuck
    uint32_t phaseMaxMs  = 8000;   // any arm phase longer than this: something is wrong
};

class Placer {
public:
    void setParams(const Params& p) { p_ = p; }

    void start(long pos, uint32_t now, uint16_t openMs) {
        why_      = Why::None;
        released_ = false;
        openMs_   = openMs;
        opening_  = closing_ = false;
        openAt_   = 0;
        endAt_    = 0;
        pos_ = lastPos_ = pos;
        enter(Phase::Out, now);
    }

    // Stops everything at once (a key). The arm stays where it is.
    void stop() {
        if (!active()) return;
        why_   = Why::Stopped;
        endAt_ = pos_;
        phase_ = Phase::Failed;
    }

    pick::Out update(long pos, uint32_t now) {
        if (pos - lastPos_ >= p_.movedPulses || lastPos_ - pos >= p_.movedPulses) {
            lastPos_    = pos;
            lastMoveMs_ = now;
        }
        pos_ = pos;
        step(now);
        pick::Out o;
        if (phase_ == Phase::Out)     o.arm = pick::armSpeed(p_.outPulses - pos_, p_.slowPulses, p_.outPwm, p_.fastPwm);
        if (phase_ == Phase::Retract) o.arm = -pick::armSpeed(pos_ - p_.inPulses, p_.slowPulses, p_.inPwm, p_.fastPwm);
        if (active()) o.grip = opening_ ? -p_.gripPwm : closing_ ? p_.gripPwm : 0;
        return o;
    }

    Phase phase() const { return phase_; }
    Why   why() const { return why_; }
    bool  active() const { return phase_ != Phase::Idle && phase_ != Phase::Done && phase_ != Phase::Failed; }
    bool  released() const { return released_; }   // the jaws have started to open
    long  arm() const { return pos_; }
    long  openAt() const { return openAt_; }       // arm position where the jaws opened
    long  endAt() const { return endAt_; }

private:
    void enter(Phase ph, uint32_t now) {
        phase_      = ph;
        phaseMs_    = now;
        lastMoveMs_ = now;
    }
    void finish() {
        endAt_ = pos_;
        phase_ = why_ == Why::None ? Phase::Done : Phase::Failed;
    }

    void jaws(uint32_t now) {
        const uint32_t t = now - jawsMs_;
        if (opening_ && (t >= openMs_ || openAt_ - pos_ >= p_.openPulses || pos_ <= p_.inPulses)) {
            opening_ = false;
            closing_ = true;
            jawsMs_  = now;
            const uint32_t left = t < openMs_ ? openMs_ - t : 0;   // this much they did not open
            closeFor_ = p_.closeMs > left ? p_.closeMs - left : 0;
        } else if (closing_ && t >= closeFor_) {
            closing_ = false;
        }
    }

    void step(uint32_t now) {
        jaws(now);
        const uint32_t inPhase = now - phaseMs_;
        const bool     stuck   = now - lastMoveMs_ >= p_.stuckMs;
        const bool     late    = inPhase >= p_.phaseMaxMs;
        switch (phase_) {
            case Phase::Out:
                if (pos_ >= p_.outPulses) {
                    enter(Phase::Settle, now);
                } else if (stuck || late) {
                    why_ = stuck ? Why::Stuck : Why::Timeout;
                    enter(Phase::Retract, now);
                }
                break;
            case Phase::Settle:
                if (inPhase >= p_.settleMs) {
                    openAt_   = pos_;
                    released_ = true;
                    opening_  = true;
                    jawsMs_   = now;
                    enter(Phase::Retract, now);
                }
                break;
            case Phase::Retract:
                if (pos_ <= p_.inPulses) {
                    if (released_) enter(Phase::Close, now);
                    else           finish();   // it still holds the cube
                } else if (stuck || late) {   // never push harder
                    if (why_ == Why::None) why_ = stuck ? Why::Stuck : Why::Timeout;
                    finish();
                }
                break;
            case Phase::Close:
                if (!opening_ && !closing_) finish();
                break;
            default:
                break;
        }
    }

    Params   p_;
    Phase    phase_      = Phase::Idle;
    Why      why_        = Why::None;
    bool     released_   = false;
    bool     opening_    = false, closing_ = false;
    uint32_t jawsMs_     = 0, closeFor_ = 0;
    uint16_t openMs_     = 0;
    uint32_t phaseMs_    = 0;
    uint32_t lastMoveMs_ = 0;
    long     pos_        = 0;
    long     lastPos_    = 0;
    long     openAt_     = 0;
    long     endAt_      = 0;
};

}  // namespace place
