#pragma once
// AUTO-TEST: fetch the water cube and put it in Habitat. The order of the steps, and where the robot is
// along the colony line. Pure logic, no Arduino: tested on the PC by test/test_autotest.
// hw_robot (key A) runs each step with the code it already has and reports here how it ended.
//   JOIN    start move T: axle onto the line, 90 deg right on the spot
//   SEEK    follow the line towards +x until the ultrasonic has passed a cube inside a pick-up area
//   PICK    line the jaws up with it, straighten, pick
//   TURN    180 deg on the spot, back onto the stripe
//   RETURN  follow the line towards -x until the jaws are about level with Habitat's middle
//   ZONE    short move, forward or backward, to exactly there
//   PLACE   arm out, let the cube go, arm in
// x = the middle of the axle, team frame, cm. d = cm driven by the wheels (+ = forward).
#include <stdint.h>
#include "config.h"

namespace autotest {

enum class Step : uint8_t { Idle, Join, Seek, Pick, Turn, Return, Zone, Place, Done, Failed };

class AutoTest {
public:
    Step  step() const { return step_; }
    bool  active() const { return step_ != Step::Idle && step_ != Step::Done && step_ != Step::Failed; }
    float x(float d) const { return step_ == Step::Turn ? x0_ : x0_ + dir_ * (d - d0_); }

    void start(float d) {
        step_  = Step::Join;
        tries_ = 0;
        anchor(cfg::AUTOTEST_START_X_CM, 1, d);
    }
    void fail() { if (active()) step_ = Step::Failed; }

    // On the line. The axle drove straight to it and turned on the spot: x is still the start's.
    void joined(float d) {
        if (step_ != Step::Join) return;
        anchor(cfg::AUTOTEST_START_X_CM, 1, d);
        step_ = Step::Seek;
    }
    // Where a cube is whose middle is now `behindUs` cm behind the ultrasonic, and whether a cube can be there.
    float cubeX(float d, float behindUs) const { return x(d) + cfg::US_AHEAD_OF_AXLE_CM - behindUs; }
    static bool inPickupArea(float cubeX) {
        for (uint8_t i = 0; i < 3; ++i)
            if (cubeX >= cfg::DEPOSIT_X_MIN[i] - cfg::AUTOTEST_X_MARGIN_CM &&
                cubeX <= cfg::DEPOSIT_X_MAX[i] + cfg::AUTOTEST_X_MARGIN_CM) return true;
        return false;
    }
    bool tooFar(float d) const { return x(d) >= cfg::AUTOTEST_MAX_X_CM; }   // end of the line, no cube
    void cubeFound() { if (step_ == Step::Seek) step_ = Step::Pick; }

    // The pick has ended. Without a cube in the jaws it seeks on, a limited number of times.
    void pickEnded(bool holding, float d) {
        if (step_ != Step::Pick) return;
        if (holding) {
            anchor(x(d), 1, d);   // turning on the spot does not change x, whatever the wheels count
            step_ = Step::Turn;
        } else {
            step_ = ++tries_ < cfg::AUTOTEST_PICK_TRIES ? Step::Seek : Step::Failed;
        }
    }
    void turned(float d) {
        if (step_ != Step::Turn) return;
        anchor(x0_, -1, d);
        step_ = Step::Return;
    }
    // cm to drive forward until the jaws are level with Habitat's middle (- = backward).
    float toZone(float d) const { return x(d) - cfg::AUTOTEST_PLACE_X_CM; }
    bool  nearZone(float d) const { return toZone(d) <= cfg::AUTOTEST_ZONE_STOP_CM; }
    void  zoneMove() { if (step_ == Step::Return) step_ = Step::Zone; }
    void  place() { if (step_ == Step::Zone) step_ = Step::Place; }
    void  placed() { if (step_ == Step::Place) step_ = Step::Done; }

private:
    void anchor(float x, int8_t dir, float d) {
        x0_  = x;
        dir_ = dir;
        d0_  = d;
    }
    Step    step_  = Step::Idle;
    uint8_t tries_ = 0;
    int8_t  dir_   = 1;      // +1 drives towards +x, -1 towards -x
    float   x0_    = 0.0f;   // x at d0_
    float   d0_    = 0.0f;
};

}  // namespace autotest
