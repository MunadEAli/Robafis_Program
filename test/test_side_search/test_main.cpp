// Side search tests (src/core/side_search.h) - run on the PC with:  pio test -e test
// A simulated robot drives past a cube; the colour sensor sees it up to 2.5 cm each side, stronger nearer the middle.
#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "core/side_search.h"
using namespace sidesearch;

void setUp() {}
void tearDown() {}

struct Sim {
    float cube = 0, reach = 2.5f;      // the cube's middle; how far to each side the sensor sees it
    bool  colour = true, hiccup = false;
    float seenFrom = 0;                // the sensor sees it only with the arm at least this far out
    float x = -5, v = 0, arm = 30;
    uint32_t now = 0;
    float maxX = -99, minX = 99;
    float far = 3.5f;                  // a cube heard at 10.5 cm
    float noise = 0;                   // each reading up to this share off
    bool  baseFirst = false;
    float movedBeforeBase = 0;         // how far the robot moved before the background was measured
    float strengthAt(float at) const {
        const float d = fabsf(at - cube);
        return d < reach ? 800.0f * (1.0f - 0.6f * d / reach) : 0.0f;
    }
    Phase run(SideSearch& s, float phaseMs = 0) {
        Params p;
        p.farX = far; p.nearX = -8; p.slowCm = 3; p.armPulses = 300; p.closerPulses = 440; p.openMs = 2000;
        p.baseFirst = baseFirst;
        s.start(p, now);
        p.baseFrom = 116; p.armFastPwm = 160;
        uint32_t next = static_cast<uint32_t>(phaseMs), baseAt = 0;
        float sum = 0, prev = 0; int k = 0; bool hic = hiccup;
        while (s.active() && now < 30000) {
            const bool based = baseAt && now - baseAt > 400;
            const Out o = s.update(x, static_cast<long>(arm), based, now);
            if (!based && fabsf(x - (-5)) > movedBeforeBase) movedBeforeBase = fabsf(x - (-5));
            if (s.wantsBase() && !baseAt) baseAt = now;
            TEST_ASSERT_TRUE(o.grip <= 0);
            TEST_ASSERT_TRUE(o.arm >= 0);
            v += (o.wheels * 0.176f - v) * 0.1f;
            x += v * 0.01f;
            arm += o.arm * 0.0215f;
            if (x > maxX) maxX = x;
            if (x < minX) minX = x;
            sum += colour && arm >= seenFrom ? strengthAt(x) : 0; ++k;
            now += 10;
            if (now >= next) {            // a measurement every 170 ms, a reading = the last two together
                next += 170;
                const float m = sum / k; sum = 0; k = 0;
                float r = (m + prev) / 2 * (1 + noise * sinf(now * 12.9f)); prev = m;
                if (r < 150) r = 0;
                if (hic && r > 300) { r = 0; hic = false; }
                const bool was = s.active();
                s.reading(r, x);
                TEST_ASSERT_TRUE(s.active() == was);   // only update() may end it: the robot looks for the end there (17 Dec)
            }
        }
        return s.phase();
    }
};

// The wheels wait for the background, and the cube is still found everywhere.
void test_background_before_driving() {
    for (float cube = -6.8f; cube <= 5.96f; cube += 1.7f) {
        Sim m; m.cube = cube; m.baseFirst = true;
        SideSearch s;
        TEST_ASSERT_TRUE(m.run(s) == Phase::Done);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.movedBeforeBase);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, cube, s.centre());
    }
}

void test_finds_the_middle_wherever_the_cube_is() {
    float worst = 0, past = 0;
    for (float cube = -6.8f; cube <= 5.96f; cube += 0.85f)
        for (float ph = 0; ph < 170; ph += 34) {
            Sim m; m.cube = cube;
            SideSearch s;
            TEST_ASSERT_TRUE(m.run(s, ph) == Phase::Done);
            worst = fmaxf(worst, fabsf(s.centre() - cube));
            past = fmaxf(past, fabsf(m.x - cube));        // where it stops
            TEST_ASSERT_TRUE(m.maxX < fmaxf(5.0f, cube + 4.0f));  // only goes on past the far end for a cube out there
        }
    char msg[80];
    snprintf(msg, sizeof msg, "worst error %.2f cm, stops at most %.2f cm past the middle", worst, past);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(past < 3.0f);
    TEST_ASSERT_TRUE(worst < 1.0f);                         // the jaws forgive ~1.5
}

// Readings 8 % off: it may stop a little early or late, and it must never lose the cube.
void test_noisy_readings() {
    float worst = 0;
    for (float cube = -5.0f; cube <= 5.01f; cube += 0.5f)
        for (float ph = 0; ph < 170; ph += 17) {
            Sim m; m.cube = cube; m.noise = 0.08f;
            SideSearch s;
            TEST_ASSERT_TRUE(m.run(s, ph) == Phase::Done);
            worst = fmaxf(worst, fabsf(s.centre() - cube));
        }
    char msg[60];
    snprintf(msg, sizeof msg, "worst error %.2f cm", worst);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(worst < 1.0f);
}

void test_no_cube_and_hiccup() {
    Sim m; m.colour = false;
    SideSearch s;
    TEST_ASSERT_TRUE(m.run(s) == Phase::NotSeen);
    TEST_ASSERT_EQUAL_UINT8(2, s.looks());
    TEST_ASSERT_TRUE(m.maxX < 5 && m.minX > -10);
    Sim h; h.hiccup = true;                                 // the first strong reading is lost
    SideSearch t;
    TEST_ASSERT_TRUE(h.run(t) == Phase::Done);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, t.centre());
}

// Nearly straight: too far from the sensor in the first look, found in the second, going forward.
void test_second_look_closer() {
    for (float cube = -3.0f; cube <= 3.01f; cube += 0.75f) {
        Sim m; m.cube = cube; m.seenFrom = 400;
        SideSearch s;
        TEST_ASSERT_TRUE(m.run(s, 50) == Phase::Done);
        TEST_ASSERT_EQUAL_UINT8(2, s.looks());
        TEST_ASSERT_FLOAT_WITHIN(1.0f, cube, s.centre());
        TEST_ASSERT_FLOAT_WITHIN(2.0f, cube + 8, s.peakAfter());   // it began at the near end, -8
        TEST_ASSERT_TRUE(m.x < cube + 6.5f);                     // and stops soon after the cube
    }
    Sim t; SideSearch s;                                         // tilted: seen in the first one, no second
    TEST_ASSERT_TRUE(t.run(s) == Phase::Done);
    TEST_ASSERT_EQUAL_UINT8(1, s.looks());
}

void test_far_end() {
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 3.5f, farAhead(10.6f, 3, 23, 2, 6));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, farAhead(2, 3, 23, 2, 6));
    TEST_ASSERT_EQUAL_FLOAT(6.0f, farAhead(25, 3, 23, 2, 6));
}

void test_stuck_and_stopped() {
    SideSearch s; Params p; p.farX = 9; p.armPulses = 300;
    s.start(p, 0);
    TEST_ASSERT_TRUE(s.update(0, 30, false, 100).wheels > 0);
    TEST_ASSERT_EQUAL_INT16(0, s.update(0, 30, false, 6000).wheels);
    TEST_ASSERT_TRUE(s.phase() == Phase::Failed);
    s.start(p, 0);
    s.stop();
    const Out o = s.update(0, 30, false, 10);
    TEST_ASSERT_TRUE(!s.active() && o.wheels == 0 && o.arm == 0 && o.grip == 0);
}

void test_how_far_out_the_cube_is() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 13.5f, depth(12, 1.5f, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 11.69f, depth(12, 1.5f, 6.75f));    // 30 deg, either side
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 11.69f, depth(12, 1.5f, -6.75f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, depth(3, 1.5f, 8));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_finds_the_middle_wherever_the_cube_is);
    RUN_TEST(test_background_before_driving);
    RUN_TEST(test_noisy_readings);
    RUN_TEST(test_no_cube_and_hiccup);
    RUN_TEST(test_second_look_closer);
    RUN_TEST(test_far_end);
    RUN_TEST(test_stuck_and_stopped);
    RUN_TEST(test_how_far_out_the_cube_is);
    return UNITY_END();
}
