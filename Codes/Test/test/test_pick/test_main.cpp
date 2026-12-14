// Pick sequence tests (src/core/pick.h) - run on the PC with:  pio test -e test
// A simulated arm: it moves 1.5 pulses per 10 ms at PWM 100 (~150 pulses/s, as on 9 Dec) and has a hard
// inner end at 0, which it must never be driven into (10 Dec: that damages the hardware). The colour
// sensor sees the cube from a set arm position on. One colour reading every 200 ms.
#include <unity.h>
#include "core/pick.h"

using namespace pick;
using colorid::Colour;

void setUp() {}
void tearDown() {}

struct Sim {
    float    pos        = 0.0f;     // pulses from the inner end, + = OUT; put fully in by hand
    long     cubeFrom   = 500;      // sensor sees the cube from here
    Colour   cube       = Colour::Blue;
    long     glimpseAt  = -1;       // one single reading of a cube colour here (stray), -1 = none
    bool     glimpsed   = false;
    float    stuckAt    = 1e9f;     // the arm cannot go farther out than this
    bool     frozen     = false;    // the arm does not move at all
    uint16_t jawsShutMs = 2700;     // how far the jaws are closed at the start (open time asked)
    uint32_t now        = 0;
    uint32_t closeMs    = 0;        // time the jaws were driven closed
    uint32_t openMs     = 0;        // time the jaws were driven open
    float    maxOut     = -1e9f;    // farthest out
    bool     pushedIntoEnd = false; // driven IN while at the inner end
    float    minWhileIn = 1e9f;     // closest to the inner end while driven IN
    Out      last;

    Phase run(Picker& p, uint32_t maxMs = 60000) {
        p.start(static_cast<long>(pos), now, jawsShutMs);
        const uint32_t end = now + maxMs;
        while (p.active() && now < end) {
            now += 10;
            if (!frozen) pos += last.arm * 0.015f;           // 1.5 pulses / 10 ms at PWM 100
            if (pos > stuckAt) pos = stuckAt;
            if (pos <= 0.0f) {
                if (last.arm < 0) pushedIntoEnd = true;
                pos = 0.0f;
            }
            if (last.arm < 0 && pos < minWhileIn) minWhileIn = pos;
            if (pos > maxOut) maxOut = pos;
            if (last.grip > 0) closeMs += 10;
            if (last.grip < 0) openMs += 10;
            if (p.wantsColour() && now % 200 == 0) {
                Colour c = static_cast<long>(pos) >= cubeFrom ? cube : Colour::None;
                if (glimpseAt >= 0 && !glimpsed && static_cast<long>(pos) >= glimpseAt) {
                    c        = Colour::Red;
                    glimpsed = true;
                }
                p.colour(c, now);
            }
            last = p.update(static_cast<long>(pos), now);
        }
        return p.phase();
    }
};

static Picker makePicker() {
    Picker p;
    Params q;
    p.setParams(q);
    return p;
}

// The whole sequence from fully in: open, reach, see the cube, extra, close, back in - and the arm
// never touches its inner end.
void test_picks_a_cube() {
    Picker p = makePicker();
    Sim    s;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.why() == Why::None);
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
    TEST_ASSERT_TRUE(p.seenAt() >= 500 && p.seenAt() <= 540);   // one reading every 200 ms: up to 30 late
    TEST_ASSERT_EQUAL(p.seenAt() + p.params().extraPulses, p.target());
    TEST_ASSERT_TRUE(s.maxOut >= p.target() && s.maxOut <= p.target() + 3);
    TEST_ASSERT_TRUE(s.closeMs >= 2700 && s.closeMs <= 2720);
    TEST_ASSERT_TRUE(s.openMs >= 2680 && s.openMs <= 2720);   // jawsShutMs, from the first update
    TEST_ASSERT_TRUE(p.endAt() <= p.params().inPulses && p.endAt() >= p.params().inPulses - 3);
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
    TEST_ASSERT_TRUE(s.minWhileIn >= p.params().inPulses - 3);
    TEST_ASSERT_FALSE(p.inShort());
}

// Nothing in reach: never past maxPulses, back in (not into the end), FAILED with NoCube.
void test_no_cube() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom = 100000;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::NoCube);
    TEST_ASSERT_TRUE(s.maxOut <= p.params().maxPulses + 3);
    TEST_ASSERT_EQUAL(0, s.closeMs);
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
    TEST_ASSERT_TRUE(p.endAt() <= p.params().inPulses);
}

// One stray reading of a cube colour: the arm stops, looks again, sees nothing, reaches on.
void test_glimpse_then_cube() {
    Picker p = makePicker();
    Sim    s;
    s.glimpseAt = 200;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_EQUAL(1, p.glimpses());
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
    TEST_ASSERT_TRUE(p.seenAt() >= 500);
}

// The arm stops moving while reaching (blocked): back in, FAILED with Stuck.
void test_stuck_reaching() {
    Picker p = makePicker();
    Sim    s;
    s.stuckAt = 250.0f;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_EQUAL(0, s.closeMs);
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
}

// Left out at the start: it comes in to inPulses first (not into the end), then reaches.
void test_starts_out_comes_in_first() {
    Picker p = makePicker();
    Sim    s;
    s.pos        = 300.0f;
    s.jawsShutMs = 0;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
    TEST_ASSERT_TRUE(s.minWhileIn >= p.params().inPulses - 3);
}

// Left out and it cannot move: FAILED Stuck in PREP, never driven OUT.
void test_cannot_come_in() {
    Picker p = makePicker();
    Sim    s;
    s.pos    = 300.0f;
    s.frozen = true;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_TRUE(s.now <= p.params().stuckMs + 20u);
    TEST_ASSERT_TRUE(s.last.arm <= 0);
}

// Jaws open already and arm in: no open push, reaching starts at once, the jaws untouched.
void test_skip_open() {
    Picker p = makePicker();
    p.start(0, 0, 0);
    const Out o = p.update(0, 10);
    TEST_ASSERT_TRUE(p.phase() == Phase::Reach);
    TEST_ASSERT_TRUE(o.arm > 0);
    TEST_ASSERT_EQUAL(0, o.grip);
}

// A cube seen near the OUT limit: EXTRA stops at maxPulses, never past it.
void test_extra_capped_at_limit() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom = 700;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_EQUAL(p.params().maxPulses, p.target());
    TEST_ASSERT_TRUE(p.capped());
    TEST_ASSERT_TRUE(s.maxOut <= p.params().maxPulses + 3);
}

// The sensor sees a cube colour while the arm is still in (the robot's own blue parts): ignored.
void test_ignores_colour_near_home() {
    Picker p = makePicker();
    Sim    s;
    s.glimpseAt = 0;   // one RED reading at once, at the inner end
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_EQUAL(0, p.glimpses());   // not even stopped for it
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
}

// The jaws open only as long as asked (how far they are closed), never the full time again.
void test_opens_only_by_the_count() {
    Picker p = makePicker();
    Sim    s;
    s.jawsShutMs = 1200;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(s.openMs >= 1180 && s.openMs <= 1220);
    Picker q = makePicker();
    Sim    t;
    t.jawsShutMs = 0;   // already open: no open push at all
    TEST_ASSERT_TRUE(t.run(q) == Phase::Done);
    TEST_ASSERT_EQUAL(0, t.openMs);
}

// Coming back in, the arm gets stuck before inPulses: it stops there (never pushes harder).
void test_stuck_coming_in() {
    Picker p = makePicker();
    p.start(0, 0, 0);
    uint32_t t   = 0;
    long     pos = 0;
    Out      o;
    while (p.phase() != Phase::Retract && t < 60000) {   // reach, see the cube at 300, close
        t += 10;
        pos += o.arm * 15 / 1000;
        if (p.wantsColour() && t % 200 == 0) p.colour(pos >= 300 ? Colour::Red : Colour::None, t);
        o = p.update(pos, t);
    }
    TEST_ASSERT_TRUE(p.phase() == Phase::Retract);
    for (int i = 0; i < 100 && p.active(); ++i) {         // it does not move any more
        t += 10;
        o = p.update(pos, t);
    }
    TEST_ASSERT_TRUE(p.phase() == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_TRUE(p.inShort());
    TEST_ASSERT_EQUAL(0, o.arm);
}

// Stop: everything off at once, not active, Why = Stopped.
void test_stop() {
    Picker p = makePicker();
    p.start(100, 0, 2700);
    Out o = p.update(100, 10);
    TEST_ASSERT_TRUE(o.arm < 0);
    p.stop();
    TEST_ASSERT_FALSE(p.active());
    TEST_ASSERT_TRUE(p.why() == Why::Stopped);
    o = p.update(100, 20);
    TEST_ASSERT_EQUAL(0, o.arm);
    TEST_ASSERT_EQUAL(0, o.grip);
}

void test_lost_sensor_stops_reach() {
    Picker p = makePicker();
    p.start(0, 0, 0);
    p.update(0, 10);
    p.sensorLost();
    const Out o = p.update(10, 20);
    TEST_ASSERT_TRUE(p.why() == Why::SensorLost);
    TEST_ASSERT_EQUAL(0, o.arm);
    TEST_ASSERT_EQUAL(0, o.grip);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_picks_a_cube);
    RUN_TEST(test_no_cube);
    RUN_TEST(test_glimpse_then_cube);
    RUN_TEST(test_stuck_reaching);
    RUN_TEST(test_starts_out_comes_in_first);
    RUN_TEST(test_cannot_come_in);
    RUN_TEST(test_skip_open);
    RUN_TEST(test_extra_capped_at_limit);
    RUN_TEST(test_ignores_colour_near_home);
    RUN_TEST(test_opens_only_by_the_count);
    RUN_TEST(test_stuck_coming_in);
    RUN_TEST(test_stop);
    RUN_TEST(test_lost_sensor_stops_reach);
    return UNITY_END();
}
