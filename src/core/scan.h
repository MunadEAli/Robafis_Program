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
//   an object), or as a FAINT object: weakHits readings within weakWindow readings, all within
//   weakSpreadCm of each other (a tilted cube far away answers only now and then). It ENDS after
//   endMisses readings in a row that don't count.
// - Width seen = x of its last reading - x of its first.
// - Distance = the SECOND-closest reading: edge readings come out up to 5 cm too long (so not the
//   mean), and a single short outlier at an edge (desk test: 7.3 cm for a cube at 14 cm) is skipped.
// - CORE width = from the first to the last reading within coreBandCm of that distance. It leaves
//   out the long readings at the edges and anything farther behind the object.
//
// The beam is a cone, so everything looks wider than it is: about 5-7 cm wider at 8-14 cm.
//   Desk test 4 (sensor still):  a 3 cm cube looked 6-9 cm wide at 8-14 cm, a 16 cm ruler 23 cm.
//   9 Dec, robot driving (tests/results/2026-12-09_cube_scan.csv): cubes looked 8.5 cm wide at 12 cm
//   and 9.5-12.7 cm at 18-20 cm; the box 13.8 cm at 8-12 cm and 14 cm at 20 cm.
// A cube far away looks wider mostly because of its edge readings: a cube at 18.3 cm read
// 22.5, 20.6, 19.9 ... 18.2 ... 20.6, 21.8, 21.3 cm and looked 12.7 cm wide (too wide: missed).
// Without the readings more than 3 cm beyond 18.3 it is 10.6 cm. A box's flat face reads the same
// distance all along, so its core width stays its full width (14 cm at 20 cm). So the cube test
// uses the core width:
//     cubeMax(d) = cubeMaxCm + cubeGrowPerCm x (d - cubeRefCm)     11.0 cm at 12 cm, 11.8 at 20 cm
// Kinds, checked in this order:
//
//        width < noiseMaxCm,        NOISE     a stray echo or two, not an object: ignore. 15 Dec: real cubes gave
//        and fewer than solidHits             3-4 good echoes in a row over only 2.5-4.0 cm and were ignored, so
//        readings within coreBandCm           a short object counts when enough echoes agree
//        width >= robotMinCm        ROBOT     the other robot (or anything that big), at any distance
//        dist > cubeMaxDistCm       FAR       farther than any cube in a deposit: never a cube
//        core <= cubeMax(dist)      CUBE
//        in between                 OBSTACLE  not a cube: don't grab
//
// Not handled: two cubes closer together than the beam is wide merge into one wide echo (OBSTACLE
// or ROBOT), a moving robot's width is meaningless, and only the corner of a robot in the beam can
// look like a cube (the colour sensor will then find no cube colour). A cube turned ~45 degrees far
// away can send NO echo at all (its faces reflect the sound sideways, like a mirror): no program can
// find it, that needs a second sensor looking at another angle.

#include <stdint.h>

namespace scan {

enum class Kind : uint8_t { Noise, Cube, Obstacle, Robot, Far };

struct Params {
    float   minCm         = 3.0f;    // closer readings are not trusted
    float   maxCm         = 25.0f;   // farther readings are not this object
    uint8_t startReadings = 2;       // readings that count: an object starts...
    uint8_t startGaps     = 1;       // ...with at most this many misses in a row between them
    uint8_t weakHits      = 3;       // or a FAINT object: this many readings that count...
    uint8_t weakWindow    = 8;       // ...within this many readings...
    float   weakSpreadCm  = 3.0f;    // ...all within this many cm of each other (0 hits = off)
    uint8_t endMisses     = 3;       // readings in a row that don't count: it ends
    float   coreBandCm    = 3.0f;    // core width: readings up to this much beyond the distance
    float   centerBandCm  = 2.0f;    // object centre: tighter band so grazing edges don't shift it
    float   noiseMaxCm    = 4.0f;    // width seen below this: NOISE
    uint8_t solidHits     = 3;       // ...unless this many readings agree (within coreBandCm)
    float   cubeMaxCm     = 11.0f;   // core width up to this at cubeRefCm: CUBE
    float   cubeRefCm     = 12.0f;   // distance where cubeMaxCm applies
    float   cubeGrowPerCm = 0.10f;   // the cube limit grows this much per cm farther (shrinks nearer)
    float   robotMinCm    = 18.0f;   // width seen from this: ROBOT
    float   cubeMaxDistCm = 22.0f;   // farther than this: FAR, never a cube
};

// The widest a cube's core may look at distance d (cm).
inline float cubeMaxAt(const Params& p, float d) {
    return p.cubeMaxCm + p.cubeGrowPerCm * (d - p.cubeRefCm);
}

struct Object {
    float   xFirst;      // x of the first reading on it, cm travelled
    float   xLast;       // x of the last reading on it
    float   width;       // width seen = xLast - xFirst
    float   coreFirst;   // x of the first reading within coreBandCm of dist
    float   coreLast;    // x of the last one
    float   core;        // core width = coreLast - coreFirst
    float   centerX;     // midpoint of readings within centerBandCm of dist
    float   centerHeading; // IMU/encoder heading logged at centerX (deg)
    float   dist;        // cm from the sensor (second-closest reading)
    uint8_t readings;    // readings that counted
    bool    faint;       // started as a FAINT object (few, scattered echoes)
    Kind    kind;
    float centre() const { return centerX; }                         // where the object really is
};

class Scanner {
public:
    // Readings kept per object for the core width. An object with more is over 24 cm wide: a ROBOT
    // whatever its core (robotMinCm 18 cm), so its core width is never needed.
    static constexpr uint8_t MAX_KEPT = 24;
    static constexpr uint8_t MAX_WEAK = 6;    // largest weakHits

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
        nRecent_ = 0;
    }

    // One reading at x (cm travelled) of cm (0 = no echo), with optional heading (deg) at that instant.
    // Returns true when an object has just ended: object() then describes it, with its kind.
    bool update(float x, float cm, float heading = 0.0f) {
        const bool hit = cm >= p_.minCm && cm <= p_.maxCm;
        if (!open_) {
            ++tick_;
            if (!hit) {                 // not started yet: too many misses cancel the readings so far
                if (run_ > 0 && ++gaps_ > p_.startGaps) run_ = 0;
                return false;
            }
            if (run_ == 0) begin(x);
            add(x, cm, heading);
            gaps_ = 0;
            if (++run_ >= p_.startReadings) {
                open(false);
                return false;
            }
            if (faintStart(x, cm, heading)) open(true);
            return false;
        }
        if (hit) {
            add(x, cm, heading);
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
        nKept_ = 0;
    }

    void add(float x, float cm, float heading) {
        obj_.xLast = x;
        if (obj_.readings < 255) ++obj_.readings;
        if (cm < near1_) {
            near2_ = near1_;
            near1_ = cm;
        } else if (cm < near2_) {
            near2_ = cm;
        }
        if (nKept_ < MAX_KEPT) {
            keptX_[nKept_]       = x;
            keptCm_[nKept_]      = cm;
            keptHeading_[nKept_] = heading;
            ++nKept_;
        }
    }

    void open(bool faint) {
        open_      = true;
        misses_    = 0;
        nRecent_   = 0;
        obj_.faint = faint;
    }

    // Remembers this reading among the recent ones; true if the last weakHits of them make a FAINT
    // object. Then the object is rebuilt from those readings.
    bool faintStart(float x, float cm, float heading) {
        const uint8_t need = p_.weakHits < MAX_WEAK ? p_.weakHits : MAX_WEAK;
        if (need < 2) return false;
        if (nRecent_ == MAX_WEAK) {               // full: forget the oldest
            for (uint8_t i = 1; i < MAX_WEAK; ++i) {
                recentTick_[i - 1]    = recentTick_[i];
                recentX_[i - 1]       = recentX_[i];
                recentCm_[i - 1]      = recentCm_[i];
                recentHeading_[i - 1] = recentHeading_[i];
            }
            --nRecent_;
        }
        recentTick_[nRecent_]    = tick_;
        recentX_[nRecent_]       = x;
        recentCm_[nRecent_]      = cm;
        recentHeading_[nRecent_] = heading;
        ++nRecent_;
        if (nRecent_ < need) return false;
        const uint8_t first = nRecent_ - need;
        if (static_cast<uint16_t>(tick_ - recentTick_[first]) >= p_.weakWindow) return false;
        float lo = recentCm_[first], hi = recentCm_[first];
        for (uint8_t i = first + 1; i < nRecent_; ++i) {
            if (recentCm_[i] < lo) lo = recentCm_[i];
            if (recentCm_[i] > hi) hi = recentCm_[i];
        }
        if (hi - lo > p_.weakSpreadCm) return false;
        begin(recentX_[first]);
        for (uint8_t i = first; i < nRecent_; ++i) add(recentX_[i], recentCm_[i], recentHeading_[i]);
        return true;
    }

    void finish() {
        obj_.width = obj_.xLast - obj_.xFirst;
        obj_.dist  = (obj_.readings >= 2) ? near2_ : near1_;
        // Core: first and last kept reading within coreBandCm of the distance.
        const float lim = obj_.dist + p_.coreBandCm;
        int16_t a = -1, b = -1;
        uint8_t agree = 0;
        for (uint8_t i = 0; i < nKept_; ++i) {
            if (keptCm_[i] <= lim) {
                ++agree;
                if (a < 0) a = i;
                b = i;
            }
        }
        if (a < 0) {                       // not kept (a very long object): use the full width
            obj_.coreFirst = obj_.xFirst;
            obj_.coreLast  = obj_.xLast;
        } else {
            obj_.coreFirst = keptX_[a];
            obj_.coreLast  = keptX_[b];
        }
        obj_.core = obj_.coreLast - obj_.coreFirst;
        // Centre: midpoint of readings within the tighter centerBandCm of dist.
        const float cLim = obj_.dist + p_.centerBandCm;
        int16_t ca = -1, cb = -1;
        for (uint8_t i = 0; i < nKept_; ++i) {
            if (keptCm_[i] <= cLim) {
                if (ca < 0) ca = i;
                cb = i;
            }
        }
        obj_.centerX = (ca >= 0) ? 0.5f * (keptX_[ca] + keptX_[cb])
                                 : 0.5f * (obj_.coreFirst + obj_.coreLast);
        // Heading at centerX: linearly interpolated from the kept readings bracketing centerX.
        if (nKept_ == 0) {
            obj_.centerHeading = 0.0f;
        } else if (nKept_ == 1 || obj_.centerX <= keptX_[0]) {
            obj_.centerHeading = keptHeading_[0];
        } else if (obj_.centerX >= keptX_[nKept_ - 1]) {
            obj_.centerHeading = keptHeading_[nKept_ - 1];
        } else {
            obj_.centerHeading = keptHeading_[0];
            for (uint8_t i = 1; i < nKept_; ++i) {
                if (keptX_[i] >= obj_.centerX) {
                    const float dx = keptX_[i] - keptX_[i - 1];
                    const float t  = dx > 1e-6f ? (obj_.centerX - keptX_[i - 1]) / dx : 0.0f;
                    obj_.centerHeading = keptHeading_[i - 1] + t * (keptHeading_[i] - keptHeading_[i - 1]);
                    break;
                }
            }
        }
        if (obj_.width < p_.noiseMaxCm && agree < p_.solidHits)           obj_.kind = Kind::Noise;
        else if (obj_.width >= p_.robotMinCm)           obj_.kind = Kind::Robot;
        else if (obj_.dist > p_.cubeMaxDistCm)          obj_.kind = Kind::Far;
        else if (obj_.core <= cubeMaxAt(p_, obj_.dist)) obj_.kind = Kind::Cube;
        else                                            obj_.kind = Kind::Obstacle;
        open_    = false;
        run_     = 0;
        nRecent_ = 0;
    }

    Params   p_{};
    Object   obj_{};
    bool     open_    = false;
    uint8_t  run_     = 0;      // readings that counted before the object started
    uint8_t  gaps_    = 0;      // misses in a row before the object started
    uint8_t  misses_  = 0;      // misses in a row since the object started
    float    near1_   = 1e9f;   // closest reading
    float    near2_   = 1e9f;   // second closest
    uint8_t  nKept_   = 0;      // readings of this object kept for the core width
    float    keptX_[MAX_KEPT]       = {};
    float    keptCm_[MAX_KEPT]      = {};
    float    keptHeading_[MAX_KEPT] = {};
    uint16_t tick_    = 0;      // readings while no object is open (for the faint start window)
    uint8_t  nRecent_ = 0;      // recent readings that counted, for the faint start
    uint16_t recentTick_[MAX_WEAK]    = {};
    float    recentX_[MAX_WEAK]       = {};
    float    recentCm_[MAX_WEAK]      = {};
    float    recentHeading_[MAX_WEAK] = {};
};

}  // namespace scan
