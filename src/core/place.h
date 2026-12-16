#pragma once
// PLACE: reach out with a cube in the jaws, let it go, come back in.
// Pure logic, no Arduino: tested on the PC by test/test_place. hw_robot drives the arm motor and the
// gripper with what update() returns. Same conventions as src/core/pick.h: positions are encoder
// pulses from the arm's inner end, arm + = OUT, grip + = CLOSE, the arm never goes into its inner end.
//   OUT      arm OUT to outPulses
//   SETTLE   arm stopped for settleMs, so the cube does not swing when it is let go
//   OPEN     jaws OPEN for openMs (never more than they are closed: the caller counts that)
//   RETRACT  arm IN to inPulses
//   CLOSE    jaws CLOSE for closeMs: open, they stand in front of the ultrasonic
// If the arm gets stuck or takes too long on the way out, the cube is NOT let go: the arm comes back
// in with it, then it is FAILED.

#include <stdint.h>
#include "core/pick.h"   // pick::Out: what the arm and the jaws do

namespace place {

enum class Phase : uint8_t { Idle, Out, Settle, Open, Retract, Close, Done, Failed };
enum class Why : uint8_t { None, Stuck, Timeout, Stopped };

struct Params {
    int16_t  outPwm      = 100;
    int16_t  inPwm       = 100;
    int16_t  gripPwm     = 120;
    long     outPulses   = 746;    // where the cube is let go
    long     inPulses    = 30;     // IN moves stop here: never into the inner end (0)
    uint16_t settleMs    = 300;
    uint16_t closeMs     = 2700;   // the empty jaws, from fully open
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
        if (phase_ == Phase::Out)     o.arm  = p_.outPwm;
        if (phase_ == Phase::Open)    o.grip = -p_.gripPwm;
        if (phase_ == Phase::Retract) o.arm  = -p_.inPwm;
        if (phase_ == Phase::Close)   o.grip = p_.gripPwm;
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

    void step(uint32_t now) {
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
                    enter(Phase::Open, now);
                }
                break;
            case Phase::Open:
                if (inPhase >= openMs_) enter(Phase::Retract, now);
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
                if (inPhase >= p_.closeMs) finish();
                break;
            default:
                break;
        }
    }

    Params   p_;
    Phase    phase_      = Phase::Idle;
    Why      why_        = Why::None;
    bool     released_   = false;
    uint16_t openMs_     = 0;
    uint32_t phaseMs_    = 0;
    uint32_t lastMoveMs_ = 0;
    long     pos_        = 0;
    long     lastPos_    = 0;
    long     openAt_     = 0;
    long     endAt_      = 0;
};

}  // namespace place
