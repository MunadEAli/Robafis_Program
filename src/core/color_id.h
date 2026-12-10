#pragma once
// COLOR ID: which cube colour the colour sensor sees, from one reading. Pure logic, no Arduino:
// tested on the PC by test/test_color_id. hw_robot uses it while the arm reaches for a cube.
//
// A reading is R, G, B and C (clear = all light) from the BH1745, white LEDs on. Its FINGERPRINT is
// r = R/C, g = G/C, b = B/C: the colour without the brightness. Each cube colour has a reference
// fingerprint (measured at 1 cm, 30 Nov 2026, tests/results/2026-11-30_color_distance.csv), and so
// does "none" (nothing in front: room light). A reading is the colour of the NEAREST reference, if
// that is a cube and it is within maxDist of it; otherwise none.
// Why "none" is a reference too: from 3 cm on, the room light wins and every cube reads close to it,
// so a far cube must not count. With the 30 Nov references, cubes are seen from about 1.5-2 cm.
//
// LED METHOD (classifyLed, what the pick uses since 10 Dec): gain x16, one reading with the white LEDs
// on and the next with them off (room light only). On minus off = only the light our own LEDs sent
// back: the room light cancels out, so a cube 3-4 cm away gives its 1 cm fingerprint (30 Nov card test,
// tests/results/2026-11-30_color_card_roomlight.csv: yellow card at 4 cm 7.01, 10.15, 1.24 vs the yellow
// cube at 1 cm 7.10, 9.86, 1.23). Nothing in front sends nothing back: LED clear below minLedC = none.
// No "none" fingerprint here: a reading is the nearest CUBE colour, if within maxLedDist of it.
// Why: on 10 Dec, with the LEDs always on (classify), yellow was seen but blue (dark, ~1/4 of yellow's
// light) was not: at 2 cm its reading is already nearer the room light than blue.

#include <stdint.h>

namespace colorid {

enum class Colour : uint8_t { None, Yellow, Blue, Red };

struct Print3 {   // a fingerprint
    float r, g, b;
};

struct Params {
    Print3   yellow{7.10f, 9.86f, 1.23f};
    Print3   blue{2.88f, 8.93f, 10.99f};
    Print3   red{12.98f, 2.85f, 1.43f};
    Print3   none{5.89f, 8.06f, 2.98f};
    float    maxDist = 3.0f;   // farther from every cube reference: none
    uint16_t minC    = 20;     // darker than this (no light at all): none
    float    minLedC    = 40.0f;   // LED method: less LED light back (clear, x16) = nothing in front
    float    maxLedDist = 3.5f;    // LED method: farther from every cube colour = none
};

struct Result {
    Colour colour = Colour::None;
    float  dist   = 0.0f;   // distance to the chosen cube's reference (0 if none)
    float  r = 0.0f, g = 0.0f, b = 0.0f;
};

inline float dist2(const Print3& a, float r, float g, float b) {
    return (a.r - r) * (a.r - r) + (a.g - g) * (a.g - g) + (a.b - b) * (a.b - b);
}

inline float sqrtApprox(float v) {   // Newton steps: enough for a distance; no <math.h> needed
    if (v <= 0.0f) return 0.0f;
    float x = v > 1.0f ? v : 1.0f;
    for (uint8_t i = 0; i < 12; ++i) x = 0.5f * (x + v / x);
    return x;
}

// The nearest cube fingerprint to (r, g, b), its colour, and the squared distance to it.
inline Colour nearestCube(const Params& p, float r, float g, float b, float& best) {
    const Print3* refs[3] = {&p.yellow, &p.blue, &p.red};
    const Colour  cols[3] = {Colour::Yellow, Colour::Blue, Colour::Red};
    best = dist2(*refs[0], r, g, b);
    Colour which = cols[0];
    for (uint8_t i = 1; i < 3; ++i) {
        const float d = dist2(*refs[i], r, g, b);
        if (d < best) {
            best  = d;
            which = cols[i];
        }
    }
    return which;
}

// LED method: R, G, B, C = LEDs on minus LEDs off (minus the baseline), counts at gain x16.
inline Result classifyLed(const Params& p, float R, float G, float B, float C) {
    Result out;
    if (C <= 0.0f) return out;
    out.r = R / C;
    out.g = G / C;
    out.b = B / C;
    if (C < p.minLedC) return out;   // nothing in front: (almost) no LED light comes back
    float best = 0.0f;
    const Colour which = nearestCube(p, out.r, out.g, out.b, best);
    if (best > p.maxLedDist * p.maxLedDist) return out;
    out.colour = which;
    out.dist   = sqrtApprox(best);
    return out;
}

inline Result classify(const Params& p, uint16_t R, uint16_t G, uint16_t B, uint16_t C) {
    Result out;
    if (C < p.minC || C == 0) return out;
    const float c = static_cast<float>(C);
    out.r = R / c;
    out.g = G / c;
    out.b = B / c;
    const float dNone = dist2(p.none, out.r, out.g, out.b);
    const Print3* refs[3] = {&p.yellow, &p.blue, &p.red};
    const Colour  cols[3] = {Colour::Yellow, Colour::Blue, Colour::Red};
    float  best  = dist2(*refs[0], out.r, out.g, out.b);
    Colour which = cols[0];
    for (uint8_t i = 1; i < 3; ++i) {
        const float d = dist2(*refs[i], out.r, out.g, out.b);
        if (d < best) {
            best  = d;
            which = cols[i];
        }
    }
    if (best >= dNone || best > p.maxDist * p.maxDist) return out;   // none is nearer, or too far
    out.colour = which;
    out.dist   = sqrtApprox(best);
    return out;
}

}  // namespace colorid
