#pragma once
// CLOSE CUBE: a cube heard nearer than cfg::CLOSE_CUBE_CM to the ultrasonic (AlHaitham, 17 Dec).
// Pure logic, no Arduino: tested on the PC by test/test_close_cube.
//
// Why: the side search drives a few cm past the cube with the gripper out at the side. A close cube is level with the
// gripper, so that drive pushes it sideways. Instead the robot
//   1. backs up along the line (or goes forward, if the cube is far ahead) until the cube is just far enough that nothing
//      on the gripper can touch it in the turn: the turn is then as small as it can be,
//   2. turns RIGHT on the spot until the arm points at the cube's middle (the front swings away from the cube),
//   3. runs the same side search along its new heading: the cube is now farther away along the arm,
//   4. picks, drives back to where it turned, and turns back to the line's heading.
//
// Robot frame: the middle of the wheel axle is 0, x = forward, y = to the left (the gripper's side), cm.
// The arm goes straight out along y at x = armX. A right turn by t (deg) puts a point (x, y) of the floor at
//   x' = x cos t - y sin t,   y' = x sin t + y cos t
// in the robot's new frame. The arm points at the cube when x' = armX.
#include <math.h>

namespace closecube {

struct Geometry {
    float usX      = 16.25f;   // the ultrasonic, ahead of the axle
    float usY      = 7.0f;     // its front face, left of the axle's middle (AlHaitham, 18 Dec)
    float armX     = 8.25f;    // the arm's line (the jaws' middle), ahead of the axle
    float sweepR   = 17.3f;    // the farthest point of the gripper from the axle's middle: what swings in a turn (see sweepRadius)
    float clearCm  = 1.0f;     // keep this much more
    float cornerCm = 2.12f;    // a cube's farthest point from its middle (half the diagonal of 3 cm): any tilt
    float halfCube = 1.5f;
    float maxBackCm  = 10.0f;  // backing up more than this: something is wrong
    float maxTurnDeg = 50.0f;
};

// The farthest point of the gripper from the axle's middle, with the arm `armOutCm` out: a corner of the open jaws
// (tips `tipsPastUs` past the ultrasonic's face, `halfJaws` to each side of the arm's line) or the colour sensor.
inline float sweepRadius(float armX, float usY, float tipsPastUs, float sensorPastUs, float halfJaws, float armOutCm) {
    const float tx = armX + halfJaws, ty = usY + tipsPastUs + armOutCm, sy = usY + sensorPastUs + armOutCm;
    const float jaws = sqrtf(tx * tx + ty * ty), sensor = sqrtf(armX * armX + sy * sy);
    return jaws > sensor ? jaws : sensor;
}

// The cube's middle, sideways from the axle's middle: the ultrasonic heard its face `dist` away.
inline float cubeY(const Geometry& g, float dist) { return g.usY + dist + g.halfCube; }

// How far ahead of the axle the cube's middle must be for the turn to be safe: then the whole cube is
// farther from the axle than anything on the gripper, whatever the angle.
inline float safeAhead(const Geometry& g, float dist) {
    const float r = g.sweepR + g.clearCm + g.cornerCm, y = cubeY(g, dist), d2 = r * r - y * y;
    return d2 > 0.0f ? sqrtf(d2) : 0.0f;
}

struct Aim {
    bool  ok       = false;
    float turnDeg  = 0.0f;   // + = turn right
    float distCm   = 0.0f;   // after the turn: the cube's face from the ultrasonic's face, along the arm (as if heard there)
};

// The cube's middle is `ahead` cm ahead of the axle and heard `dist` from the ultrasonic.
inline Aim aim(const Geometry& g, float ahead, float dist) {
    Aim a;
    const float y = cubeY(g, dist), r = sqrtf(ahead * ahead + y * y);
    if (r <= g.armX) return a;
    const float t = acosf(g.armX / r) - atan2f(y, ahead);   // radians, + = right
    a.turnDeg = t * (180.0f / 3.14159265f);
    a.distCm  = sqrtf(r * r - g.armX * g.armX) - g.halfCube - g.usY;
    a.ok      = a.turnDeg > 0.0f && a.turnDeg <= g.maxTurnDeg;
    return a;
}

struct Plan {
    bool  ok     = false;
    float backCm = 0.0f;   // back up this much along the line first (- = forward)
    Aim   turn;            // then this, from there
};

// `ahead`: where the cube's middle is now, ahead of the axle (- = behind it).
inline Plan plan(const Geometry& g, float ahead, float dist) {
    Plan p;
    const float need = safeAhead(g, dist);
    p.backCm = need - ahead;
    if (p.backCm > g.maxBackCm || p.backCm < -g.maxBackCm) return p;
    p.turn = aim(g, need, dist);
    p.ok   = p.turn.ok;
    return p;
}

}  // namespace closecube
