#pragma once
// PICK: reach for a cube with the arm until the colour sensor sees it, grip it, pull it back in.
// Pure logic, no Arduino: tested on the PC by test/test_pick. hw_robot drives the arm motor and the
// gripper with what update() returns, and passes it each colour reading (src/core/color_id.h).
//
// The arm is a rack on an encoder motor. Its INNER end is a hard stop; its OUT end is NOT, so the arm
// never goes past maxPulses from the inner end. The colour sensor rides on the gripper, a little ahead
// of the jaws' middle, and sees a cube from ~1.5-2 cm. The jaws have no sensor: they are timed, and
// the caller counts how far they are closed, so they are opened only by that much (never past open).
//   PREP     arm IN until it stops at its inner end (that is 0 from then on), jaws OPEN, together.
//            The arm must MOVE before a stop counts as the inner end: an arm that does not move at all
//            (battery off, jammed far out) would otherwise be taken as "home" wherever it is. If it
//            does not move, it pushes harder (homeBoostPwm) up to homeBreakMs, then gives up (NoMove),
//            unless the caller knows it is already at the inner end (knownHome).
//   REACH    arm OUT slowly; each colour reading is passed in with colour(). Readings closer in than
//            lookFromPulses are ignored: there the sensor may see the robot's own (blue) parts
//   CONFIRM  a cube colour: arm stopped; after confirmMs (no blur from moving) the next reading
//            decides: a cube colour goes on, none = it was a glimpse, reach on
//   EXTRA    arm OUT extraPulses more, so the jaws' middle comes level with the cube's middle
//   CLOSE    jaws CLOSE for closeMs
//   RETRACT  arm IN until it stops at its inner end
// If it goes wrong (no cube up to maxPulses, the arm stuck, a phase too long), the arm comes back in
// first, then it is FAILED.
// Units: arm encoder pulses, + = OUT (the caller applies the motor's sign). Outputs in robot terms:
// arm + = OUT, grip + = CLOSE.

#include <stdint.h>
#include "core/color_id.h"

namespace pick {

enum class Phase : uint8_t { Idle, Prep, Reach, Confirm, Extra, Close, Retract, Done, Failed };
enum class Why : uint8_t { None, NoCube, Stuck, NoHome, NoMove, Timeout, Stopped };

struct Params {
    int16_t  reachPwm    = 100;    // arm OUT (reach, extra)
    int16_t  homePwm     = 100;    // arm IN (prep, retract): gentle, it ends against the stop
    int16_t  homeBoostPwm = 150;   // PREP, the arm has not moved at all yet: push harder...
    uint16_t homeBoostAfterMs = 300;   // ...after this long
    uint16_t homeBreakMs = 1000;   // not moved at all after this long: NoMove (unless knownHome)
    int16_t  gripPwm     = 120;
    uint16_t closeMs     = 1800;   // jaws closing on the cube (open -> holding it)
    long     maxPulses   = 830;    // never farther out than this from the inner end
    long     extraPulses = 85;     // after the cube is seen
    long     lookFromPulses = 60;  // colour readings closer in than this are ignored
    uint8_t  movedPulses = 2;      // moved at least this much: still moving
    uint16_t stallMs     = 150;    // going IN: no move for this long = at the inner end
    uint16_t stuckMs     = 400;    // going OUT: no move for this long = stuck
    uint16_t confirmMs   = 350;    // stopped at the first sight: wait, then one clean reading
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

    // openMs: how long to open the jaws (how far they are closed now; 0 = already open).
    // knownHome: the caller knows the arm is at its inner end (then not moving there is fine).
    void start(long pos, uint32_t now, uint16_t openMs, bool knownHome) {
        why_      = Why::None;
        seen_     = colorid::Colour::None;
        first_    = colorid::Colour::None;
        seenAt_   = 0;
        target_   = 0;
        endAt_    = 0;
        glimpses_ = 0;
        homed_    = false;
        moved_    = false;
        short_    = false;
        openMs_   = openMs;
        knownHome_ = knownHome;
        zero_     = pos;
        lastPos_  = pos;
        enter(Phase::Prep, now);
    }

    // Stops everything at once (a key). The arm stays where it is.
    void stop() {
        if (!active()) return;
        why_   = Why::Stopped;
        phase_ = Phase::Failed;
    }

    // Every few ms with the arm's encoder (pulses, + = OUT). Returns what the motors should do.
    Out update(long pos, uint32_t now) {
        if (pos - lastPos_ >= p_.movedPulses || lastPos_ - pos >= p_.movedPulses) {
            lastPos_    = pos;
            lastMoveMs_ = now;
            moved_      = true;
        }
        pos_ = pos;
        step(now);
        return output(now);
    }

    // A colour reading (only used while reaching or confirming).
    void colour(colorid::Colour c, uint32_t now) {
        if (phase_ == Phase::Reach) {
            if (c == colorid::Colour::None || arm() < p_.lookFromPulses) return;
            first_ = c;
            enter(Phase::Confirm, now);   // stop the arm and look again, still
        } else if (phase_ == Phase::Confirm) {
            if (now - phaseMs_ < p_.confirmMs) return;   // measured while still moving: skip
            if (c == colorid::Colour::None) {             // a glimpse: reach on
                ++glimpses_;
                enter(Phase::Reach, now);
                return;
            }
            seen_   = c;
            seenAt_ = arm();
            target_ = seenAt_ + p_.extraPulses;
            if (target_ > p_.maxPulses) target_ = p_.maxPulses;
            enter(Phase::Extra, now);
        }
    }

    Phase           phase() const { return phase_; }
    Why             why() const { return why_; }
    bool            active() const { return phase_ != Phase::Idle && phase_ != Phase::Done && phase_ != Phase::Failed; }
    bool            wantsColour() const { return phase_ == Phase::Reach || phase_ == Phase::Confirm; }
    bool            homed() const { return homed_; }      // the inner end was found in PREP
    long            zero() const { return zero_; }        // the encoder there (valid once homed)
    long            arm() const { return pos_ - zero_; }  // pulses from the inner end, + = OUT
    colorid::Colour seen() const { return seen_; }        // the cube's colour (confirmed)
    colorid::Colour first() const { return first_; }      // the last first-sight colour
    long            seenAt() const { return seenAt_; }    // arm position where it was confirmed
    long            target() const { return target_; }    // where EXTRA goes
    bool            capped() const { return target_ < seenAt_ + p_.extraPulses; }   // by maxPulses
    long            endAt() const { return endAt_; }      // arm position at the end
    uint8_t         glimpses() const { return glimpses_; }
    bool            extraShort() const { return short_; } // EXTRA got stuck before its target

private:
    void enter(Phase ph, uint32_t now) {
        phase_      = ph;
        phaseMs_    = now;
        lastMoveMs_ = now;   // stall / stuck timers start again
    }

    void fail(Why w, uint32_t now) {   // arm back in first
        why_ = w;
        enter(Phase::Retract, now);
    }

    void finish() {
        endAt_ = arm();
        phase_ = why_ == Why::None ? Phase::Done : Phase::Failed;
    }

    void step(uint32_t now) {
        const uint32_t inPhase = now - phaseMs_;
        const uint32_t still   = now - lastMoveMs_;
        switch (phase_) {
            case Phase::Prep:
                if (!homed_) {
                    if (moved_ || knownHome_) {
                        if (still >= p_.stallMs) {   // moved in, then stopped: the inner end
                            homed_ = true;
                            zero_  = pos_;
                        }
                    } else if (inPhase >= p_.homeBreakMs) {
                        why_ = Why::NoMove;   // never moved: where is the arm? Don't move it out blind
                        finish();
                        return;
                    }
                    if (!homed_ && inPhase >= p_.phaseMaxMs) {
                        why_ = Why::NoHome;   // it never stopped: where is the arm? Don't move it more
                        finish();
                        return;
                    }
                }
                if (homed_ && inPhase >= openMs_) enter(Phase::Reach, now);
                break;
            case Phase::Reach:
                if (arm() >= p_.maxPulses)       fail(Why::NoCube, now);
                else if (still >= p_.stuckMs)    fail(Why::Stuck, now);
                else if (inPhase >= p_.phaseMaxMs) fail(Why::Timeout, now);
                break;
            case Phase::Confirm:
                if (inPhase >= static_cast<uint32_t>(p_.confirmMs) + p_.readWaitMs) enter(Phase::Reach, now);
                break;
            case Phase::Extra:
                if (arm() >= target_) {
                    enter(Phase::Close, now);
                } else if (still >= p_.stuckMs || inPhase >= p_.phaseMaxMs) {
                    short_ = true;   // blocked: grip where it is
                    enter(Phase::Close, now);
                }
                break;
            case Phase::Close:
                if (inPhase >= p_.closeMs) enter(Phase::Retract, now);
                break;
            case Phase::Retract:
                if (still >= p_.stallMs) {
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
            case Phase::Prep: {
                const bool boost = !moved_ && !knownHome_ && now - phaseMs_ >= p_.homeBoostAfterMs;
                o.arm  = homed_ ? 0 : -(boost ? p_.homeBoostPwm : p_.homePwm);
                o.grip = now - phaseMs_ < openMs_ ? -p_.gripPwm : 0;
                break;
            }
            case Phase::Reach:
            case Phase::Extra:   o.arm  = p_.reachPwm; break;
            case Phase::Close:   o.grip = p_.gripPwm;  break;
            case Phase::Retract: o.arm  = -p_.homePwm; break;
            default:             break;
        }
        return o;
    }

    Params          p_;
    Phase           phase_      = Phase::Idle;
    Why             why_        = Why::None;
    colorid::Colour seen_       = colorid::Colour::None;
    colorid::Colour first_      = colorid::Colour::None;
    uint32_t        phaseMs_    = 0;
    uint32_t        lastMoveMs_ = 0;
    long            pos_        = 0;
    long            lastPos_    = 0;
    long            zero_       = 0;
    uint16_t        openMs_     = 0;
    long            seenAt_     = 0;
    long            target_     = 0;
    long            endAt_      = 0;
    uint8_t         glimpses_   = 0;
    bool            homed_      = false;
    bool            moved_      = false;   // the arm has moved since start()
    bool            knownHome_  = false;
    bool            short_      = false;
};

}  // namespace pick
