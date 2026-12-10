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
