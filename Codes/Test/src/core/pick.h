#pragma once
// PICK: reach for a cube with the arm until the colour sensor sees it, grip it, pull it back in.
// Pure logic, no Arduino: tested on the PC by test/test_pick. hw_robot drives the arm motor and the
// gripper with what update() returns, and passes it each colour reading (src/core/color_id.h).
//
// The arm is a rack on an encoder motor. Positions are encoder pulses from its INNER end (the caller's
// 0: the arm was put fully in by hand). The arm never drives INTO its inner end (10 Dec: hitting it
// damages the hardware): every IN move stops at inPulses, by the encoder. Its OUT end has no stop:
// never past maxPulses. The colour sensor rides on the gripper, ~3 cm ahead of the jaws' middle. The
// jaws have no sensor: they are timed, and the caller counts how far they are closed, so they are
// opened only by that much (never past open).
//   PREP     jaws OPEN (openMs); the arm IN to inPulses if it is farther out
//   REACH    arm OUT slowly; each colour reading is passed in with colour(). Readings closer in than
//            lookFromPulses are ignored: there the sensor may see the robot's own (blue) parts
//   CONFIRM  a cube colour: arm stopped; after confirmMs (no blur from moving) the next reading
//            decides: a cube colour goes on, none = it was a glimpse, reach on
//   EXTRA    arm OUT extraPulses more, so the jaws' middle comes level with the cube's middle
//   CLOSE    jaws CLOSE for closeMs
//   RETRACT  arm IN to inPulses
// If it goes wrong (no cube up to maxPulses, the arm stuck, a phase too long), the arm comes back in
// first, then it is FAILED.
// Outputs in robot terms: arm + = OUT, grip + = CLOSE (the caller applies the motors' signs).

#include <stdint.h>
#include "core/color_id.h"

namespace pick {

enum class Phase : uint8_t { Idle, Prep, Reach, Confirm, Extra, Close, Retract, Done, Failed };
enum class Why : uint8_t { None, NoCube, Stuck, Timeout, Stopped, SensorLost };

struct Params {
    int16_t  reachPwm    = 100;    // arm OUT (reach, extra)
    int16_t  inPwm       = 100;    // arm IN (prep, retract)
    int16_t  gripPwm     = 120;
    uint16_t closeMs     = 2700;   // jaws closing on the cube
    long     inPulses    = 30;     // IN moves stop here: never into the inner end (0)
    long     maxPulses   = 820;    // never farther out than this
    long     extraPulses = 168;    // after the cube is seen
    long     lookFromPulses = 60;  // colour readings closer in than this are ignored
    uint8_t  movedPulses = 2;      // moved at least this much: still moving
    uint16_t stuckMs     = 400;    // driven, no move for this long = stuck
    uint16_t confirmMs   = 500;    // stopped at the first sight: wait, then one clean reading
    uint16_t readWaitMs  = 1000;   // no reading this long after confirmMs: reach on
    uint32_t phaseMaxMs  = 8000;   // any arm phase longer than this: something is wrong
};

struct Out {
    int16_t arm  = 0;   // + = OUT
    int16_t grip = 0;   // + = CLOSE
};

class Picker {
public:
    void          setParams(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }

    // pos: arm pulses from its inner end. openMs: how long to open the jaws (how far they are
    // closed now; 0 = already open).
    void start(long pos, uint32_t now, uint16_t openMs) {
        why_      = Why::None;
        seen_     = colorid::Colour::None;
        first_    = colorid::Colour::None;
        seenAt_   = 0;
        target_   = 0;
        endAt_    = 0;
        glimpses_ = 0;
        short_    = false;
        openMs_   = openMs;
        startMs_  = now;
        pos_      = pos;
        lastPos_  = pos;
        enter(Phase::Prep, now);
    }

    // Stops everything at once (a key). The arm stays where it is.
    void stop() {
        if (!active()) return;
        why_   = Why::Stopped;
        endAt_ = pos_;
        phase_ = Phase::Failed;
    }

    void sensorLost() {
        if (!wantsColour()) return;
        stop();
        why_ = Why::SensorLost;
    }

    // Every few ms with the arm's position (pulses from its inner end). Returns what the motors do.
    Out update(long pos, uint32_t now) {
        if (pos - lastPos_ >= p_.movedPulses || lastPos_ - pos >= p_.movedPulses) {
            lastPos_    = pos;
            lastMoveMs_ = now;
        }
        pos_ = pos;
        if (active() && now - startMs_ >= 24000UL) {
            why_ = Why::Timeout;
            finish();
        } else {
            step(now);
        }
        return output(now);
    }

    // A colour reading (only used while reaching or confirming).
    void colour(colorid::Colour c, uint32_t now) {
        if (phase_ == Phase::Reach) {
            if (c == colorid::Colour::None || pos_ < p_.lookFromPulses) return;
            first_ = c;
            enter(Phase::Confirm, now);   // stop the arm and look again, still
        } else if (phase_ == Phase::Confirm) {
            if (now - phaseMs_ < p_.confirmMs) return;   // measured while still moving: skip
            if (c != first_) {             // a glimpse: reach on
                ++glimpses_;
                enter(Phase::Reach, now);
                return;
            }
            seen_   = c;
            seenAt_ = pos_;
            target_ = seenAt_ + p_.extraPulses;
            if (target_ > p_.maxPulses) target_ = p_.maxPulses;
            enter(Phase::Extra, now);
        }
    }

    Phase           phase() const { return phase_; }
    Why             why() const { return why_; }
    bool            active() const { return phase_ != Phase::Idle && phase_ != Phase::Done && phase_ != Phase::Failed; }
    bool            wantsColour() const { return phase_ == Phase::Reach || phase_ == Phase::Confirm; }
    long            arm() const { return pos_; }          // pulses from the inner end, + = OUT
    colorid::Colour seen() const { return seen_; }        // the cube's colour (confirmed)
    colorid::Colour first() const { return first_; }      // the last first-sight colour
    long            seenAt() const { return seenAt_; }    // arm position where it was confirmed
    long            target() const { return target_; }    // where EXTRA goes
    bool            capped() const { return target_ < seenAt_ + p_.extraPulses; }   // by maxPulses
    long            endAt() const { return endAt_; }      // arm position at the end
    uint8_t         glimpses() const { return glimpses_; }
    bool            extraShort() const { return short_; } // EXTRA got stuck before its target
    bool            inShort() const { return endAt_ > p_.inPulses; }   // stopped coming in early (stuck)

private:
    void enter(Phase ph, uint32_t now) {
        phase_      = ph;
        phaseMs_    = now;
        lastMoveMs_ = now;   // the stuck timer starts again
    }

    void fail(Why w, uint32_t now) {   // arm back in first
        why_ = w;
        enter(Phase::Retract, now);
    }

    void finish() {
        endAt_ = pos_;
        phase_ = why_ == Why::None ? Phase::Done : Phase::Failed;
    }

    bool armOutside() const { return pos_ > p_.inPulses; }   // farther out than where IN moves stop

    void step(uint32_t now) {
        const uint32_t inPhase = now - phaseMs_;
        const uint32_t still   = now - lastMoveMs_;
        switch (phase_) {
            case Phase::Prep:
                if (armOutside()) {   // coming in first
                    if (still >= p_.stuckMs) {
                        why_ = Why::Stuck;   // cannot even come in: don't move it out
                        finish();
                    } else if (inPhase >= p_.phaseMaxMs) {
                        why_ = Why::Timeout;
                        finish();
                    }
                } else if (inPhase >= openMs_) {
                    enter(Phase::Reach, now);
                }
                break;
            case Phase::Reach:
                if (pos_ >= p_.maxPulses)          fail(Why::NoCube, now);
                else if (still >= p_.stuckMs)      fail(Why::Stuck, now);
                else if (inPhase >= p_.phaseMaxMs) fail(Why::Timeout, now);
                break;
            case Phase::Confirm:
                if (inPhase >= static_cast<uint32_t>(p_.confirmMs) + p_.readWaitMs) enter(Phase::Reach, now);
                break;
            case Phase::Extra:
                if (pos_ >= target_) {
                    enter(Phase::Close, now);
                } else if (still >= p_.stuckMs || inPhase >= p_.phaseMaxMs) {
                    short_ = true;
                    fail(still >= p_.stuckMs ? Why::Stuck : Why::Timeout, now);
                }
                break;
            case Phase::Close:
                if (inPhase >= p_.closeMs) enter(Phase::Retract, now);
                break;
            case Phase::Retract:
                if (!armOutside()) {
                    finish();
                } else if (still >= p_.stuckMs) {
                    if (why_ == Why::None) why_ = Why::Stuck;
                    finish();
                } else if (inPhase >= p_.phaseMaxMs) {
                    if (why_ == Why::None) why_ = Why::Timeout;
                    finish();
                }
                break;
            default:
                break;
        }
    }

    Out output(uint32_t now) const {
        Out o;
        switch (phase_) {
            case Phase::Prep:
                o.arm  = armOutside() ? -p_.inPwm : 0;
                o.grip = now - phaseMs_ < openMs_ ? -p_.gripPwm : 0;
                break;
            case Phase::Reach:
            case Phase::Extra:   o.arm  = p_.reachPwm; break;
            case Phase::Close:   o.grip = p_.gripPwm;  break;
            case Phase::Retract: o.arm  = armOutside() ? -p_.inPwm : 0; break;
            default:             break;
        }
        return o;
    }

    Params          p_;
    Phase           phase_      = Phase::Idle;
    Why             why_        = Why::None;
    colorid::Colour seen_       = colorid::Colour::None;
    colorid::Colour first_      = colorid::Colour::None;
    uint32_t        startMs_    = 0;
    uint32_t        phaseMs_    = 0;
    uint32_t        lastMoveMs_ = 0;
    uint16_t        openMs_     = 0;
    long            pos_        = 0;
    long            lastPos_    = 0;
    long            seenAt_     = 0;
    long            target_     = 0;
    long            endAt_      = 0;
    uint8_t         glimpses_   = 0;
    bool            short_      = false;
};

}  // namespace pick
