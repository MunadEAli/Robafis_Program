#pragma once
// PICK: reach for a cube with the arm until the colour sensor sees it, grip it, pull it back in.
// Pure logic, no Arduino: tested on the PC by test/test_pick. hw_robot drives the arm motor and the
// gripper with what update() returns, and passes it each colour reading (src/core/color_id.h).
//
// The arm is a rack on an encoder motor. Positions are encoder pulses from its INNER end (the caller's
// 0: the arm was put fully in by hand). The arm never drives INTO its inner end (10 Dec: hitting it
// damages the hardware): every IN move stops at inPulses, by the encoder. Its OUT end has no stop:
// never past maxPulses. The colour sensor rides on the gripper, ~3.5 cm ahead of the jaws' middle (16 Dec). The
// jaws have no sensor: they are timed, and the caller counts how far they are closed, so they are
// opened only by that much (never past open).
//   PREP     jaws OPEN (openMs); the arm IN to inPulses if it is farther out
//   REACH    arm OUT slowly; each colour reading is passed in with colour(). Readings closer in than
//            lookFromPulses are ignored: there the sensor may see the robot's own (blue) parts
//   CONFIRM  a cube colour: arm stopped; after confirmMs (no blur from moving) the next reading
//            gives the colour. None = lost again (the cube is at the edge of what the sensor sees):
//            the first sight counts, go on all the same (16 Dec: reaching on past it lost the cube)
//   EXTRA    arm OUT extraPulses more, so the jaws' middle comes level with the cube's middle
//   CLOSE    jaws CLOSE for closeMs
// Up to clearPulses there can be no cube (AlHaitham, 17 Dec): until there the jaws go on opening while the arm
// is already on its way out, and the arm goes fast (fastPwm); it waits there if the jaws are not open yet.
// Where it goes to a known place, it goes fast too, except for the last slowPulses.
//   RETRACT  arm IN to inPulses
// If it goes wrong while reaching (no cube up to maxPulses, the arm stuck, too long), the jaws CLOSE
// right there, then the arm comes in (AlHaitham, 16 Dec: the open jaws may well be round a cube the
// sensor did not see). It ends FAILED, but gripped() is true: they may hold a cube. Nothing can tell.
// Outputs in robot terms: arm + = OUT, grip + = CLOSE (the caller applies the motors' signs).

#include <stdint.h>
#include "core/color_id.h"

namespace pick {

enum class Phase : uint8_t { Idle, Prep, Reach, Confirm, Extra, Close, Retract, Done, Failed };
enum class Why : uint8_t { None, NoCube, Stuck, Timeout, Stopped };

// Arm speed towards a known place: fast, then slow for the last bit, so that it stops where it should.
inline int16_t armSpeed(long toGo, long slowPulses, int16_t slowPwm, int16_t fastPwm) {
    return toGo > slowPulses && fastPwm > slowPwm ? fastPwm : slowPwm;
}

struct Params {
    int16_t  fastPwm     = 0;      // arm, both ways; 0 = always the slow ones
    long     slowPulses  = 100;
    long     clearPulses = 0;      // no cube up to here; 0 = not known: the jaws open before the arm goes out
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
    uint16_t readWaitMs  = 1000;   // no reading this long after confirmMs: the first sight counts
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
    // armOut: the jaws are open and the arm is just short of the cube (after a side search): no PREP, reach from there.
    void start(long pos, uint32_t now, uint16_t openMs, bool armOut = false) {
        why_      = Why::None;
        seen_     = colorid::Colour::None;
        first_    = colorid::Colour::None;
        seenAt_   = 0;
        target_   = 0;
        endAt_    = 0;
        unsure_   = false;
        short_    = false;
        gripped_  = false;
        openMs_   = openMs;
        startMs_  = now;
        pos_      = pos;
        lastPos_  = pos;
        enter(armOut ? Phase::Reach : Phase::Prep, now);
    }

    // After a side search: the jaws are open and level with the cube, whose colour and distance are known.
    // Straight to EXTRA: out to target, grip, in.
    void grab(long pos, uint32_t now, long target, colorid::Colour c) {
        start(pos, now, 0, true);
        seen_ = first_ = c;
        seenAt_ = pos;
        aimAt(target, now);
    }

    // Stops everything at once (a key). The arm stays where it is.
    void stop() {
        if (!active()) return;
        why_   = Why::Stopped;
        endAt_ = pos_;
        phase_ = Phase::Failed;
    }

    // Every few ms with the arm's position (pulses from its inner end). Returns what the motors do.
    Out update(long pos, uint32_t now) {
        if (pos - lastPos_ >= p_.movedPulses || lastPos_ - pos >= p_.movedPulses) {
            lastPos_    = pos;
            lastMoveMs_ = now;
        }
        if (phase_ != Phase::Prep && held(now)) lastMoveMs_ = now;   // waiting for the jaws is not being stuck
        pos_ = pos;
        step(now);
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
            goToCube(c, now);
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
    bool            capped() const { return capped_; }   // by maxPulses
    long            endAt() const { return endAt_; }      // arm position at the end
    bool            unsure() const { return unsure_; }    // lost on the second look: going by the first sight
    bool            gripped() const { return gripped_; }  // the jaws have closed: they may hold a cube
    bool            extraShort() const { return short_; } // EXTRA got stuck before its target
    bool            inShort() const { return endAt_ > p_.inPulses; }   // stopped coming in early (stuck)

private:
    void enter(Phase ph, uint32_t now) {
        phase_      = ph;
        phaseMs_    = now;
        lastMoveMs_ = now;   // the stuck timer starts again
    }

    void fail(Why w, uint32_t now) {   // close anyway, then the arm comes in
        why_ = w;
        grip(now);
    }

    void finish() {
        endAt_ = pos_;
        phase_ = why_ == Why::None ? Phase::Done : Phase::Failed;
    }

    bool opening(uint32_t now) const { return now - startMs_ < openMs_; }
    bool held(uint32_t now) const { return opening(now) && pos_ >= p_.clearPulses; }   // it may only go on with open jaws

    bool armOutside() const { return pos_ > p_.inPulses; }   // farther out than where IN moves stop

    void goToCube(colorid::Colour c, uint32_t now) {   // c = the second look
        unsure_ = c == colorid::Colour::None;
        seen_   = unsure_ ? first_ : c;
        seenAt_ = pos_;
        aimAt(seenAt_ + p_.extraPulses, now);
    }

    void aimAt(long target, uint32_t now) {
        capped_ = target > p_.maxPulses;
        target_ = capped_ ? p_.maxPulses : target;
        enter(Phase::Extra, now);
    }

    void grip(uint32_t now) {
        gripped_ = true;
        enter(Phase::Close, now);
    }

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
                } else if (!opening(now) || p_.clearPulses > pos_) {
                    enter(Phase::Reach, now);
                }
                break;
            case Phase::Reach:
                if (pos_ >= p_.maxPulses)          fail(Why::NoCube, now);
                else if (still >= p_.stuckMs)      fail(Why::Stuck, now);
                else if (inPhase >= p_.phaseMaxMs) fail(Why::Timeout, now);
                break;
            case Phase::Confirm:
                if (inPhase >= static_cast<uint32_t>(p_.confirmMs) + p_.readWaitMs)
                    goToCube(colorid::Colour::None, now);
                break;
            case Phase::Extra:
                if (held(now) || (opening(now) && pos_ >= target_)) break;
                if (pos_ >= target_) {
                    grip(now);
                } else if (still >= p_.stuckMs || inPhase >= p_.phaseMaxMs) {
                    short_ = true;   // blocked: grip where it is
                    grip(now);
                }
                break;
            case Phase::Close:
                if (inPhase >= p_.closeMs) enter(Phase::Retract, now);
                break;
            case Phase::Retract:
                if (!armOutside() || still >= p_.stuckMs) {   // in (or stuck: never push harder)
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

    int16_t fast(int16_t slow) const { return p_.fastPwm > slow ? p_.fastPwm : slow; }
    int16_t inSpeed() const {
        return armOutside() ? -armSpeed(pos_ - p_.inPulses, p_.slowPulses, p_.inPwm, p_.fastPwm) : 0;
    }

    Out output(uint32_t now) const {
        Out o;
        switch (phase_) {
            case Phase::Prep:
                o.arm = inSpeed();
                break;
            case Phase::Reach:   o.arm = held(now) ? 0 : pos_ < p_.clearPulses ? fast(p_.reachPwm) : p_.reachPwm; break;
            case Phase::Extra:   o.arm = held(now) || pos_ >= target_ ? 0 : armSpeed(target_ - pos_, p_.slowPulses, p_.reachPwm, p_.fastPwm); break;
            case Phase::Close:   o.grip = p_.gripPwm;  break;
            case Phase::Retract: o.arm  = inSpeed(); break;
            default:             break;
        }
        if (phase_ >= Phase::Prep && phase_ <= Phase::Extra && opening(now)) o.grip = -p_.gripPwm;
        return o;
    }

    Params          p_;
    Phase           phase_      = Phase::Idle;
    Why             why_        = Why::None;
    colorid::Colour seen_       = colorid::Colour::None;
    colorid::Colour first_      = colorid::Colour::None;
    uint32_t        phaseMs_    = 0;
    uint32_t        lastMoveMs_ = 0;
    uint32_t        startMs_    = 0;
    uint16_t        openMs_     = 0;
    long            pos_        = 0;
    long            lastPos_    = 0;
    long            seenAt_     = 0;
    long            target_     = 0;
    long            endAt_      = 0;
    bool            unsure_     = false;
    bool            short_      = false;
    bool            capped_     = false;   // EXTRA cut at maxPulses
    bool            gripped_    = false;   // the jaws have closed
};

}  // namespace pick
