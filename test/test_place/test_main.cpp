// Place sequence tests (src/core/place.h) - run on the PC with:  pio test -e test
// Simulated arm: 1.5 pulses per 10 ms at PWM 100, as in test_pick.
#include <unity.h>
#include "config.h"
#include "core/place.h"

using namespace place;

void setUp() {}
void tearDown() {}

struct Sim {
    float     pos     = 0.0f;
    float     stuckAt = 1e9f;    // the arm cannot go farther out than this
    float     jamIn   = -1.0f;   // coming in, the arm stops here
    uint32_t  now     = 0;
    uint32_t  openMs  = 0;       // time the jaws were driven open
    uint32_t  closeMs = 0;       // time the jaws were driven closed
    bool      closedOut = false; // ...with the arm still out
    bool      openedMoving = false;
    float     maxOut  = 0.0f, minIn = 1e9f;
    pick::Out last;

    void step(Placer& p) {
        now += 10;
        pos += last.arm * 0.015f;
        if (pos > stuckAt) pos = stuckAt;
        if (last.arm < 0 && pos < jamIn) pos = jamIn;
        if (pos > maxOut) maxOut = pos;
        if (last.arm < 0 && pos < minIn) minIn = pos;
        if (last.grip < 0) { openMs += 10; if (last.arm) openedMoving = true; }
        if (last.grip > 0) { closeMs += 10; if (pos > 35) closedOut = true; }
        last = p.update(static_cast<long>(pos), now);
    }
    Phase run(Placer& p, uint16_t open = 1800) {
        p.start(static_cast<long>(pos), now, open);
        for (int i = 0; i < 6000 && p.active(); ++i) step(p);
        return p.phase();
    }
};

void test_places_the_cube() {
    Placer p;
    Params q;
    q.outPulses = cfg::PLACE_ARM_PULSES;
    p.setParams(q);
    Sim s;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.released());
    TEST_ASSERT_INT_WITHIN(5, cfg::PLACE_ARM_PULSES, p.openAt());
    TEST_ASSERT_TRUE(s.maxOut < cfg::PLACE_ARM_PULSES + 5);
    TEST_ASSERT_UINT32_WITHIN(20, 1800, s.openMs);      // slow arm: 270 pulses in 1.8 s, fully open before the 285
    TEST_ASSERT_TRUE(s.openedMoving);                   // opening while the arm comes in
    TEST_ASSERT_UINT32_WITHIN(30, 2700, s.closeMs);
    TEST_ASSERT_TRUE(s.closedOut);                      // and closing again straight after
    TEST_ASSERT_TRUE(s.minIn > 20.0f);          // never near the inner end
    TEST_ASSERT_EQUAL_INT16(0, s.last.arm);
}

// Fast arm: the jaws stop opening after 3 cm and close by as much as they opened (+ what was open before).
void test_fast_arm_opens_less() {
    Placer p;
    Params q;
    q.fastPwm = 200;
    p.setParams(q);
    Sim s;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_UINT32_WITHIN(40, 285 / 0.3f, s.openMs);   // 3 pulses per 10 ms
    TEST_ASSERT_UINT32_WITHIN(40, s.openMs + 900, s.closeMs);
    TEST_ASSERT_TRUE(s.maxOut < 746 + 5);
    TEST_ASSERT_TRUE(s.minIn > 25.0f);
}

void test_stuck_going_out_keeps_the_cube() {
    Placer p;
    Sim s;
    s.stuckAt = 300;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_FALSE(p.released());
    TEST_ASSERT_EQUAL_UINT32(0, s.openMs);
    TEST_ASSERT_EQUAL_UINT32(0, s.closeMs);
    TEST_ASSERT_TRUE(p.endAt() <= 30);
}

void test_stuck_coming_in_stops_pushing() {
    Placer p;
    Sim s;
    s.jamIn = 400;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_TRUE(p.released());
    TEST_ASSERT_EQUAL_INT16(0, s.last.arm);
}

void test_stop() {
    Placer p;
    Sim s;
    p.start(0, 0, 1800);
    for (int i = 0; i < 50; ++i) s.step(p);
    TEST_ASSERT_TRUE(s.last.arm > 0);
    p.stop();
    TEST_ASSERT_FALSE(p.active());
    TEST_ASSERT_EQUAL_INT16(0, p.update(80, s.now + 10).arm);
    TEST_ASSERT_TRUE(p.why() == Why::Stopped);
    TEST_ASSERT_FALSE(p.released());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_places_the_cube);
    RUN_TEST(test_fast_arm_opens_less);
    RUN_TEST(test_stuck_going_out_keeps_the_cube);
    RUN_TEST(test_stuck_coming_in_stops_pushing);
    RUN_TEST(test_stop);
    return UNITY_END();
}
