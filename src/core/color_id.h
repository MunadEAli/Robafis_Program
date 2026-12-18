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
//
// BACKGROUND MIX (classifyMix, what the pick uses since the evening of 10 Dec): on the robot, with
// nothing in front, the LED light still comes back from whatever is behind (R, G, B, C about 3500,
// 5700, 3700, 500 on the desk: as much as a cube). Subtracting that background was wrong: a cube in
// front HIDES it, so a blue cube came out with R and G below zero, and blue was never found
// (logs/device-monitor-261210-165556.log). So a reading D (on minus off) is fitted as
//     D = a * background + k * (r, g, b, 1) of a cube colour,   0 <= a <= 1 (how much is still seen),
//                                                               k >= 0 (the cube's clear light)
// for each cube colour, by weighted least squares (each channel weighted by 1 / its counts). The
// colour that fits best counts if: the fit is close (relative error <= maxMixErr), clearly better than
// the next colour (minMixRatio times), and the cube sends enough light back (k >= minCubeC).
// With no background (all 0) it is a plain fingerprint fit.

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
    float    maxMixErr   = 0.12f;  // background mix: worse fit (relative error) = none
    float    minMixRatio = 1.8f;   // the next colour must fit this many times worse
    float    minCubeC    = 120.0f; // less clear light from the cube (k, x16) = none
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

struct MixResult {
    Colour colour = Colour::None;   // the answer
    Colour best   = Colour::None;   // the best fitting colour, even when it does not count
    float  err    = 1.0f;           // its relative fit error
    float  next   = 1.0f;           // the next best colour's
    float  cubeC  = 0.0f;           // k: the cube's clear light
    float  share  = 0.0f;           // a: how much of the background is still seen
};

inline float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

// Fits D = a * bg + k * (f.r, f.g, f.b, 1), 0 <= a <= 1, k >= 0. Returns the relative error.
inline float mixFit(const float D[4], const float bg[4], const Print3& f, float& a, float& k) {
    const float F[4] = {f.r, f.g, f.b, 1.0f};
    float w[4];
    float sbb = 0, sff = 0, sbf = 0, sdb = 0, sdf = 0, sdd = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        const float n = D[i] + bg[i];
        w[i] = 1.0f / (n > 1.0f ? n : 1.0f);   // big counts are noisier
        sbb += w[i] * bg[i] * bg[i];
        sff += w[i] * F[i] * F[i];
        sbf += w[i] * bg[i] * F[i];
        sdb += w[i] * D[i] * bg[i];
        sdf += w[i] * D[i] * F[i];
        sdd += w[i] * D[i] * D[i];
    }
    const float det = sbb * sff - sbf * sbf;
    if (det > 1e-6f * sbb * sff && sbb > 0.0f) {
        a = (sdb * sff - sdf * sbf) / det;
        k = (sbb * sdf - sbf * sdb) / det;
    } else {   // no background: a plain fit
        a = 0.0f;
        k = sdf / sff;
    }
    if (a < 0.0f || a > 1.0f) {
        a = clamp01(a);
        k = (sdf - a * sbf) / sff;
    }
    if (k < 0.0f) {
        k = 0.0f;
        a = sbb > 0.0f ? clamp01(sdb / sbb) : 0.0f;
    }
    float e2 = 0.0f;
    for (uint8_t i = 0; i < 4; ++i) {
        const float e = D[i] - a * bg[i] - k * F[i];
        e2 += w[i] * e * e;
    }
    return sdd > 0.0f ? sqrtApprox(e2 / sdd) : 1.0f;
}

// D, bg = R, G, B, C (LEDs on minus off, x16): this reading, and the background (nothing in front).
inline MixResult classifyMix(const Params& p, const float D[4], const float bg[4]) {
    MixResult out;
    if (D[3] <= 0.0f) return out;
    const Print3* refs[3] = {&p.yellow, &p.blue, &p.red};
    const Colour  cols[3] = {Colour::Yellow, Colour::Blue, Colour::Red};
    for (uint8_t i = 0; i < 3; ++i) {
        float a = 0.0f, k = 0.0f;
        const float e = mixFit(D, bg, *refs[i], a, k);
        if (out.best == Colour::None || e < out.err) {
            if (out.best != Colour::None) out.next = out.err;
            out.best  = cols[i];
            out.err   = e;
            out.cubeC = k;
            out.share = a;
        } else if (e < out.next) {
            out.next = e;
        }
    }
    if (out.cubeC < p.minCubeC) return out;                // too little light from a cube
    if (out.err > p.maxMixErr) return out;                 // fits no cube colour well
    if (out.next < p.minMixRatio * out.err) return out;    // two colours fit about as well
    out.colour = out.best;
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

// Is this background the plain mat? A background taken with the sensor over a cube, or over a deposit's edge line, makes the
// mat itself look like a cube colour afterwards (18 Dec: over a blue cube, the plain mat came out "yellow" and the arm went
// there). The colour (R/C, G/C, B/C) must be within ratioTol of the mat's, and C within cLow..cHigh times the mat's.
inline bool looksLikeMat(const float bg[4], const float mat[4], float ratioTol, float cLow, float cHigh) {
    if (bg[3] <= 0.0f || mat[3] <= 0.0f) return false;
    if (bg[3] < cLow * mat[3] || bg[3] > cHigh * mat[3]) return false;
    for (uint8_t i = 0; i < 3; ++i) {
        const float want = mat[i] / mat[3], got = bg[i] / bg[3];
        if (got < want * (1.0f - ratioTol) || got > want * (1.0f + ratioTol)) return false;
    }
    return true;
}

}  // namespace colorid
