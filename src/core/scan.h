#pragma once
// SCAN: cube or robot from the side ultrasonic, by how wide the object looks while the robot drives
// past it. Pure logic, no Arduino: tested on the PC by test/test_scan. The desk program hw_robot
// runs it while following the line (key g) and stops at a cube.
//
// How (plan, "SCAN: cube or robot from the side ultrasonic"):
// - One reading every few cm while the robot drives forward: x = how far the robot has travelled
//   (cm, from the encoders), cm = the echo distance (0 = no echo).
// - A reading counts if it is between minCm and maxCm. maxCm = the far edge of the deposit: farther
//   echoes are the room, the other side of the field, or nothing; closer than minCm is not trusted.
// - An object STARTS after startReadings readings in a row that count (one stray echo is not an
//   object) and ENDS after endMisses readings in a row that don't (a dropout or two inside is ok).
// - Apparent width = x of its last reading - x of its first.
//
// The beam is a cone, so an object looks wider than it is, and more so the farther away it is:
//     w_app = w + 2 d spread          (spread = tan of half the effective beam angle)
// Desk test 4 (tests/results/2026-11-27_ultrasonic.csv): a 3 cm cube looked 7-9 cm wide at 8-14 cm,
// a 16 cm ruler 23 cm at 10 cm. A fixed limit on w_app ("cube up to 12 cm") would fail for a cube
// deep in a deposit: at 20 cm it should look about 13 cm wide. So the width is estimated back,
//     w = w_app - 2 d spread
// and the limits apply to w. With spread 0.25 the desk test gives w = 2-5 cm for the cube and 18 cm
// for the 16 cm ruler: a wide gap between "cube" and "robot".
//
// Distance d = the SECOND-closest reading: edge readings come out up to 5 cm too long (so not the
// mean), and a single short outlier at an edge (desk test: 7.3 cm for a cube at 14 cm) is skipped.
//
// Kind:  w_app < noiseMaxCm      NOISE     a stray echo or two, not an object: ignore
//        w <= cubeMaxCm          CUBE
//        w >= robotMinCm         ROBOT     the other robot (or anything that big)
//        in between              OBSTACLE  not a cube: don't grab
//
// Not handled: two cubes closer together than the beam is wide merge into one wide echo (OBSTACLE
// or ROBOT), and a moving robot's width is meaningless. Both are fine for the auto-test.

#include <stdint.h>

namespace scan {

enum class Kind : uint8_t { Noise, Cube, Obstacle, Robot };

struct Params {
    float   minCm         = 3.0f;    // closer readings are not trusted
    float   maxCm         = 25.0f;   // farther readings are not this object
    uint8_t startReadings = 2;       // readings in a row that count: an object starts
    uint8_t endMisses     = 3;       // readings in a row that don't: it ends
    float   spread        = 0.25f;   // extra apparent width per side, per cm of distance
    float   noiseMaxCm    = 4.0f;    // apparent width below this: NOISE
    float   cubeMaxCm     = 7.0f;    // estimated width up to this: CUBE
    float   robotMinCm    = 11.0f;   // estimated width from this: ROBOT
};

struct Object {
    float   xFirst;      // x of the first reading on it, cm travelled
    float   xLast;       // x of the last reading on it
    float   width;       // apparent width = xLast - xFirst
    float   trueWidth;   // estimated real width = width - 2 dist spread (can be < 0 for a cube)
    float   dist;        // cm from the sensor (second-closest reading)
    uint8_t readings;    // readings that counted
    Kind    kind;
    float centre() const { return 0.5f * (xFirst + xLast); }
};

class Scanner {
public:
    Scanner() = default;
    explicit Scanner(const Params& p) : p_(p) {}

    void setParams(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }

    // Forgets everything (a new scan leg starts).
    void reset() {
        open_   = false;
        run_    = 0;
        misses_ = 0;
    }

    // One reading at x (cm travelled) of cm (0 = no echo). Returns true when an object has just
    // ended: object() then describes it, with its kind.
    bool update(float x, float cm) {
        const bool hit = cm >= p_.minCm && cm <= p_.maxCm;
        if (!open_) {
            if (!hit) {                 // not started yet: a miss cancels the readings so far
                run_ = 0;
                return false;
            }
            if (run_ == 0) begin(x);
            add(x, cm);
            if (++run_ >= p_.startReadings) {
                open_   = true;
                misses_ = 0;
            }
            return false;
        }
        if (hit) {
            add(x, cm);
            misses_ = 0;
            return false;
        }
        if (++misses_ < p_.endMisses) return false;
        finish();
        return true;
    }

    // Ends an object still in view (the robot stopped before it ended). True if there was one.
    bool flush() {
        if (!open_) {
            run_ = 0;
            return false;
        }
        finish();
        return true;
    }

    bool seeing() const { return open_; }       // an object has started and not ended yet
    const Object& object() const { return obj_; }
    float closest() const { return near1_; }    // closest reading of the current object, cm

private:
    void begin(float x) {
        obj_.xFirst   = x;
        obj_.xLast    = x;
        obj_.readings = 0;
        near1_ = near2_ = 1e9f;
    }

    void add(float x, float cm) {
        obj_.xLast = x;
        if (obj_.readings < 255) ++obj_.readings;
        if (cm < near1_) {
            near2_ = near1_;
            near1_ = cm;
        } else if (cm < near2_) {
            near2_ = cm;
        }
    }

    void finish() {
        obj_.width     = obj_.xLast - obj_.xFirst;
        obj_.dist      = (obj_.readings >= 2) ? near2_ : near1_;
        obj_.trueWidth = obj_.width - 2.0f * obj_.dist * p_.spread;
        if (obj_.width < p_.noiseMaxCm)          obj_.kind = Kind::Noise;
        else if (obj_.trueWidth <= p_.cubeMaxCm) obj_.kind = Kind::Cube;
        else if (obj_.trueWidth >= p_.robotMinCm) obj_.kind = Kind::Robot;
        else                                      obj_.kind = Kind::Obstacle;
        open_ = false;
        run_  = 0;
    }

    Params  p_{};
    Object  obj_{};
    bool    open_   = false;
    uint8_t run_    = 0;      // readings in a row before the object started
    uint8_t misses_ = 0;      // misses in a row since the object started
    float   near1_  = 1e9f;   // closest reading
    float   near2_  = 1e9f;   // second closest
};

}  // namespace scan
