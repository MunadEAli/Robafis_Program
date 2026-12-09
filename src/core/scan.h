#pragma once
// SCAN: cube or robot from the side ultrasonic, by how wide the object looks while the robot drives
// past it, and how far away it is. Pure logic, no Arduino: tested on the PC by test/test_scan. The
// desk program hw_robot runs it while following the line (key g) and stops at a cube.
//
// How (plan, "SCAN: cube or robot from the side ultrasonic"):
// - One reading every few cm while the robot drives forward: x = how far the robot has travelled
//   (cm, from the encoders), cm = the echo distance (0 = no echo).
// - A reading counts if it is between minCm and maxCm. maxCm = the far edge of the deposit: farther
//   echoes are the room, the other side of the field, or nothing; closer than minCm is not trusted.
// - An object STARTS after startReadings readings that count, with at most startGaps misses in a row
//   between them (a cube's echo can come back only every other reading; one stray echo is still not
//   an object). It ENDS after endMisses readings in a row that don't count.
// - Width seen = x of its last reading - x of its first.
// - Distance = the SECOND-closest reading: edge readings come out up to 5 cm too long (so not the
//   mean), and a single short outlier at an edge (desk test: 7.3 cm for a cube at 14 cm) is skipped.
//
// The beam is a cone, so everything looks wider than it is: about 5-7 cm wider at 8-14 cm.
//   Desk test 4 (sensor still):   a 3 cm cube looked 6-9 cm wide at 8-14 cm, a 16 cm ruler 23 cm.
//   9 Dec, robot driving:         a cube at 11.5-12 cm looked 8.5 cm wide; two objects at 8-12 cm
//                                 looked 13.8 cm wide (not cubes); two at 19-20 cm looked 10.8 and
//                                 13.9 cm wide, and one of them was a box much bigger than a cube.
// A small cube looks wider the farther away it is (the beam widens), but a flat box face looked
// about as wide at 20 cm as at 8-12 cm. The first version subtracted the whole beam widening
// (2 x distance x 0.25 = 10 cm at 20 cm) and so took the box at 20 cm for a cube.
// Cubes can be anywhere in the deposit, up to ~20 cm from the sensor (Munad, 9 Dec). So the widest
// a cube may look grows with its distance, but more gently, through the 9 Dec points:
//     cubeMax(d) = cubeMaxCm + cubeGrowPerCm x (d - cubeRefCm)     11.0 cm at 12 cm, 12.5 at 20 cm
// (cube 8.5 at 12 cm and, taken as a cube, 10.8 at 18.8 cm: inside; box 13.8 at 8-12 cm and 13.9
// at 19.7 cm: outside). Kinds, checked in this order:
//
//        width < noiseMaxCm         NOISE     a stray echo or two, not an object: ignore
//        width >= robotMinCm        ROBOT     the other robot (or anything that big), at any distance
//        dist > cubeMaxDistCm       FAR       farther than any cube in a deposit: never a cube
//        width <= cubeMax(dist)     CUBE
//        in between                 OBSTACLE  not a cube: don't grab
//
// Not handled: two cubes closer together than the beam is wide merge into one wide echo (OBSTACLE
// or ROBOT), a moving robot's width is meaningless, and only the corner of a robot in the beam can
// look like a cube (the colour sensor will then find no cube colour). Fine for the auto-test.

#include <stdint.h>

namespace scan {

enum class Kind : uint8_t { Noise, Cube, Obstacle, Robot, Far };

struct Params {
    float   minCm         = 3.0f;    // closer readings are not trusted
    float   maxCm         = 25.0f;   // farther readings are not this object
    uint8_t startReadings = 2;       // readings that count: an object starts...
    uint8_t startGaps     = 1;       // ...with at most this many misses in a row between them
    uint8_t endMisses     = 3;       // readings in a row that don't count: it ends
    float   noiseMaxCm    = 4.0f;    // width seen below this: NOISE
    float   cubeMaxCm     = 11.0f;   // width seen up to this at cubeRefCm: CUBE
    float   cubeRefCm     = 12.0f;   // distance where cubeMaxCm applies
    float   cubeGrowPerCm = 0.19f;   // the cube limit grows this much per cm farther (shrinks nearer)
    float   robotMinCm    = 18.0f;   // width seen from this: ROBOT
    float   cubeMaxDistCm = 22.0f;   // farther than this: FAR, never a cube
};

// The widest a cube may look at distance d (cm).
inline float cubeMaxAt(const Params& p, float d) {
    return p.cubeMaxCm + p.cubeGrowPerCm * (d - p.cubeRefCm);
}

struct Object {
    float   xFirst;      // x of the first reading on it, cm travelled
    float   xLast;       // x of the last reading on it
    float   width;       // width seen = xLast - xFirst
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
        gaps_   = 0;
        misses_ = 0;
    }

    // One reading at x (cm travelled) of cm (0 = no echo). Returns true when an object has just
    // ended: object() then describes it, with its kind.
    bool update(float x, float cm) {
        const bool hit = cm >= p_.minCm && cm <= p_.maxCm;
        if (!open_) {
            if (!hit) {                 // not started yet: too many misses cancel the readings so far
                if (run_ > 0 && ++gaps_ > p_.startGaps) run_ = 0;
                return false;
            }
            if (run_ == 0) begin(x);
            add(x, cm);
            gaps_ = 0;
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
        obj_.width = obj_.xLast - obj_.xFirst;
        obj_.dist  = (obj_.readings >= 2) ? near2_ : near1_;
        if (obj_.width < p_.noiseMaxCm)                  obj_.kind = Kind::Noise;
        else if (obj_.width >= p_.robotMinCm)            obj_.kind = Kind::Robot;
        else if (obj_.dist > p_.cubeMaxDistCm)           obj_.kind = Kind::Far;
        else if (obj_.width <= cubeMaxAt(p_, obj_.dist)) obj_.kind = Kind::Cube;
        else                                             obj_.kind = Kind::Obstacle;
        open_ = false;
        run_  = 0;
    }

    Params  p_{};
    Object  obj_{};
    bool    open_   = false;
    uint8_t run_    = 0;      // readings that counted before the object started
    uint8_t gaps_   = 0;      // misses in a row before the object started
    uint8_t misses_ = 0;      // misses in a row since the object started
    float   near1_  = 1e9f;   // closest reading
    float   near2_  = 1e9f;   // second closest
};

}  // namespace scan
