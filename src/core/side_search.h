#pragma once
// SIDE SEARCH: find where a cube really is along the line, with the colour sensor: the start of every pick after a cube stop.
// Pure logic, no Arduino: tested on the PC by test/test_side_search.
//
// Why: the ultrasonic hears a cube from where the robot stands square to its face. A tilted cube is really
// (distance + 1.5 cm) x sin(tilt) to one side: 4.6 cm at 20 deg, 12 cm away (17 Dec). The jaws forgive ~1.5 cm.
//   GO    (AlHaitham's idea, 17 Dec) drive a little past the place the ultrasonic gave. Meanwhile the jaws open, the arm goes
//         out until the jaw tips are just short of the cube, and the colour sensor measures the background on its way out.
//         With baseFirst the wheels wait for the background: measured while driving, the sensor could be over the cube by
//         then, and a blue cube was read as red or yellow and placed 5-8 cm wrong (17 Dec). It costs nothing: GO waits for
//         the jaws to open anyway (2 s)
//   BASE  only if the background is not measured yet: stand and wait for it
//   BACK  slowly backward. Each colour reading has a strength (the light the cube sends back): it rises, peaks
//         and falls. The moment it no longer rises (flat, or falling), stop: the robot is in front of the cube
//         (AlHaitham, 17 Dec). At the edge of the cube the strength is low and jumps about: below flatFrom only a clear
//         fall counts
//   FORTH slowly forward again, if
//         - it fell from the very first reading of BACK on: the cube is farther ahead than GO went; or
//         - BACK saw nothing. Then the cube is nearly straight, and the arm first goes a little farther out (CLOSER)
// The open jaws are 6.5 cm wide, so a jaw tip gets to the cube before the sensor, and a tilted cube has a corner up to
// 2.5 cm nearer than the face the ultrasonic heard: with the tips 2 cm short they pushed it along (17 Dec). So the first
// look keeps farther away. From there only a tilted cube is seen. Nothing seen = nearly straight = no near corner to hit.
// The caller then lets the pick go on from there.
// x = cm along the line, + = forward. Outputs: wheels + = forward, arm + = OUT, grip + = CLOSE.
#include <math.h>
#include <stdint.h>
#include "core/pick.h"   // pick::armSpeed

namespace sidesearch {

enum class Phase : uint8_t { Idle, Go, Base, Back, Closer, Forth, Done, NotSeen, Failed };

struct Params {
    float    farX      = 0.0f;    // GO ends here...
    float    nearX     = 0.0f;    // ...BACK gives up here
    float    moreCm    = 4.0f;    // ...or this much later, if it is just seeing a cube. FORTH too, past farX
    float    slowCm    = 0.0f;    // GO: the last cm at backPwm, so that it does not roll on past farX
    long     armPulses = 30;      // arm out to here (from its inner end)
    long     closerPulses = 0;    // second look, farther out than armPulses; else no second look
    long     baseFrom  = 0;       // GO: background from here on (closer in, the sensor may see the robot itself)
    bool     baseFirst = false;   // GO: the wheels wait until the background is measured, so the sensor is not over the cube then
    uint16_t openMs    = 0;       // jaws opening time
    int16_t  goPwm     = 100;
    int16_t  backPwm   = 40;
    int16_t  armPwm    = 100;     // the last armSlowPulses...
    int16_t  armFastPwm = 0;      // ...and before them (0 = always armPwm)
    long     armSlowPulses = 100;
    int16_t  gripPwm   = 120;
    float    rise      = 1.05f;   // a reading less than this x the one before: no longer rising...
    float    minStep   = 0.5f;    // ...with the robot at least this many cm farther...
    float    flatFrom  = 250.0f;  // ...counts once the strongest is at least this
    float    fallen    = 0.5f;    // weaker than this share of the strongest: past the cube in any case
    float    flat      = 0.95f;   // at least this share of the strongest: flat, not falling
    uint16_t baseMaxMs = 2000;
    uint16_t phaseMaxMs = 6000;   // longer = something is stuck
};

// How far past the place heard GO drives (AlHaitham, 17 Dec): nearCm for the nearest possible cube, farCm for the farthest one.
inline float farAhead(float dist, float nearDist, float farDist, float nearCm, float farCm) {
    if (dist <= nearDist) return nearCm;
    if (dist >= farDist)  return farCm;
    return nearCm + (farCm - nearCm) * (dist - nearDist) / (farDist - nearDist);
}

// How far out (sideways from the ultrasonic) the cube's middle is. The ultrasonic heard its face `dist` away, square to it, so
// the middle is dist + half away from there, in the direction of the face: `off` cm along the line, the rest sideways.
inline float depth(float dist, float half, float off) {
    const float r = dist + half, d2 = r * r - off * off;
    return d2 > 0.0f ? sqrtf(d2) : 0.0f;
}

struct Out {
    int16_t wheels = 0, arm = 0, grip = 0;
};

class SideSearch {
public:
    void start(const Params& p, uint32_t now) {
        p_      = p;
        looks_  = 0;
        arm_    = 0;
        beyond_ = false;
        forget();
        enter(Phase::Go, now);
    }
    void stop() { if (active()) phase_ = Phase::Failed; }

    Phase   phase() const { return phase_; }
    bool    active() const { return phase_ >= Phase::Go && phase_ <= Phase::Forth; }
    bool    wantsBase() const { return phase_ == Phase::Base || (phase_ == Phase::Go && arm_ >= p_.baseFrom); }
    float   centre() const { return centre_; }
    uint8_t looks() const { return looks_; }
    float   peakAfter() const { return fabsf(centre_ - lookX_); }   // cm from where the last look began
    float   strongest() const { return s_[best()]; }
    uint8_t readings() const { return seen_; }   // readings with a cube colour, in the last look

    Out update(float x, long arm, bool baseReady, uint32_t now) {
        Out o;
        arm_ = arm;
        const uint32_t t = now - since_;
        if (phase_ == Phase::Go) {
            if (x >= p_.farX) arrived_ = true;             // rolling back a little must not start it again
            const bool out  = arm >= p_.armPulses;
            const bool open = t >= p_.openMs;
            if (arrived_ && out && open) {
                enter(Phase::Base, now);
            } else if (t >= p_.phaseMaxMs) {
                phase_ = Phase::Failed;
            } else {
                o.wheels = arrived_ || (p_.baseFirst && !baseReady) ? 0 : x >= p_.farX - p_.slowCm ? p_.backPwm : p_.goPwm;
                o.arm    = out ? 0 : armTo(p_.armPulses);
                o.grip   = open ? 0 : -p_.gripPwm;
            }
        }
        if (phase_ == Phase::Base) {
            if (baseReady)                         look(Phase::Back, x, now);
            else if (now - since_ >= p_.baseMaxMs) phase_ = Phase::Failed;   // the colour sensor does not answer
        }
        if (phase_ == Phase::Back) {
            // Over a cube at the near end: go on until it has passed.
            if (passed_ && best() == 0 && s_[1] < p_.flat * s_[0]) {
                beyond_ = true;                  // it fell from the start on: the cube is farther ahead
                look(Phase::Forth, x, now);
            } else if (passed_ || x <= (seen_ > 0 ? p_.nearX - p_.moreCm : p_.nearX)) {
                if (seen_ == 0 && p_.closerPulses > p_.armPulses) enter(Phase::Closer, now);
                else finish();
            }
            else if (now - since_ >= p_.phaseMaxMs) phase_ = Phase::Failed;
            else                                o.wheels = static_cast<int16_t>(-p_.backPwm);
        } else if (phase_ == Phase::Closer) {
            if (arm >= p_.closerPulses)      look(Phase::Forth, x, now);
            else if (t >= p_.phaseMaxMs)     phase_ = Phase::Failed;
            else                             o.arm = armTo(p_.closerPulses);
        }
        if (phase_ == Phase::Forth) {
            if (passed_ || x >= (seen_ > 0 || beyond_ ? p_.farX + p_.moreCm : p_.farX)) finish();
            else if (now - since_ >= p_.phaseMaxMs) phase_ = Phase::Failed;
            else                                o.wheels = p_.backPwm;
        }
        return o;
    }

    // Each colour reading: strength = the light back from the cube, 0 = no cube colour. A reading is a pair of
    // measurements (LEDs on, off), 340 ms long: its middle is where the robot was at the reading before.
    // It only notes that the cube has passed: the search always ends in update(), where the caller sees it end.
    void reading(float strength, float x) {
        if ((phase_ != Phase::Back && phase_ != Phase::Forth) || passed_) return;
        const float at = haveX_ ? lastX_ : x;
        lastX_ = x;
        haveX_ = true;
        if (strength > 0.0f) ++seen_;
        if (seen_ == 0) n_ = 0;                  // before the cube: only the last reading is kept
        else if (n_ > 0 && fabsf(at - x_[n_ - 1]) < p_.minStep) {   // hardly moved since (starting, turning back): not "flat"
            x_[n_ - 1] = at;
            s_[n_ - 1] = strength;
            return;
        }
        x_[n_] = at;
        s_[n_] = strength;
        ++n_;
        if (seen_ == 0) return;
        if (n_ < 2) return;
        const float top = s_[best()];
        const bool  notRising = s_[n_ - 2] > 0.0f && strength < p_.rise * s_[n_ - 2];
        if ((notRising && top >= p_.flatFrom) || strength < p_.fallen * top || n_ == MAX) passed_ = true;
    }

private:
    static constexpr uint8_t MAX = 24;
    void enter(Phase p, uint32_t now) {
        phase_   = p;
        since_   = now;
        arrived_ = false;
    }
    void forget() {
        n_ = seen_ = 0;
        s_[0] = 0.0f;
        haveX_ = passed_ = false;
    }
    void look(Phase p, float x, uint32_t now) {
        forget();
        ++looks_;
        lookX_ = x;
        enter(p, now);
    }
    int16_t armTo(long to) const { return pick::armSpeed(to - arm_, p_.armSlowPulses, p_.armPwm, p_.armFastPwm); }
    uint8_t best() const {   // the strongest reading
        uint8_t b = 0;
        for (uint8_t i = 1; i < n_; ++i) if (s_[i] > s_[b]) b = i;
        return b;
    }
    void finish() {
        if (seen_ == 0) { phase_ = Phase::NotSeen; return; }
        const uint8_t top = best();
        centre_ = x_[top];
        if (top + 1 < n_ && s_[top + 1] >= p_.flat * s_[top]) centre_ = 0.5f * (x_[top] + x_[top + 1]);   // flat: between the two
        phase_  = Phase::Done;
    }

    Params   p_;
    Phase    phase_ = Phase::Idle;
    uint32_t since_ = 0;
    long     arm_ = 0;
    bool     arrived_ = false, haveX_ = false, passed_ = false, beyond_ = false;
    float    lastX_ = 0.0f, centre_ = 0.0f, lookX_ = 0.0f;
    float    x_[MAX] = {}, s_[MAX] = {};
    uint8_t  n_ = 0, seen_ = 0, looks_ = 0;
};

}  // namespace sidesearch
