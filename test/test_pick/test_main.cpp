// Pick sequence tests (src/core/pick.h) - run on the PC with:  pio test -e test
// A simulated arm: it moves 1.5 pulses per 10 ms at PWM 100 (~150 pulses/s, as on 9 Dec), stops hard
// at its inner end, and the colour sensor sees the cube from a set arm position on. One colour
// reading every 200 ms, as on the robot.
#include <unity.h>
#include "core/pick.h"

using namespace pick;
using colorid::Colour;

void setUp() {}
void tearDown() {}

struct Sim {
    float    pos        = 300.0f;   // encoder pulses, + = OUT; starts 300 out
    float    innerEnd   = 0.0f;     // the hard stop
    long     cubeFrom   = 500;      // sensor sees the cube from here (pulses from the inner end)
    Colour   cube       = Colour::Blue;
    long     glimpseAt  = -1;       // one single reading of a cube colour here (stray), -1 = none
    bool     glimpsed   = false;
    float    stuckAt    = 1e9f;     // the arm cannot go farther out than this
    bool     innerStop  = true;     // false: no inner end (broken rack)
    uint32_t now        = 0;
    uint32_t closeMs    = 0;        // time the jaws were driven closed
    uint32_t openMs     = 0;        // time the jaws were driven open
    float    maxOut     = -1e9f;    // farthest out
    Out      last;

    long relative() const { return static_cast<long>(pos - innerEnd); }

    // Runs the picker until it ends or the time is up. Returns the final phase.
    Phase run(Picker& p, uint32_t maxMs = 60000) {
        p.start(static_cast<long>(pos), now);
        const uint32_t end = now + maxMs;
        while (p.active() && now < end) {
            now += 10;
            pos += last.arm * 0.015f;                        // 1.5 pulses / 10 ms at PWM 100
            if (innerStop && pos < innerEnd) pos = innerEnd;
            if (pos > stuckAt) pos = stuckAt;
            if (pos > maxOut) maxOut = pos;
            if (last.grip > 0) closeMs += 10;
            if (last.grip < 0) openMs += 10;
            if (p.wantsColour() && now % 200 == 0) {
                Colour c = relative() >= cubeFrom ? cube : Colour::None;
                if (glimpseAt >= 0 && !glimpsed && relative() >= glimpseAt) {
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

// The whole sequence: home, open, reach, see the cube, extra, close, back in.
void test_picks_a_cube() {
    Picker p = makePicker();
    Sim    s;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.why() == Why::None);
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
    TEST_ASSERT_TRUE(p.homed());
    TEST_ASSERT_EQUAL(0, p.zero());                          // the inner end of the simulated arm
    // Seen at 500 or a little after (one reading every 200 ms = up to 30 pulses late).
    TEST_ASSERT_TRUE(p.seenAt() >= 500 && p.seenAt() <= 540);
    TEST_ASSERT_EQUAL(p.seenAt() + p.params().extraPulses, p.target());
    TEST_ASSERT_TRUE(s.maxOut >= p.target() && s.maxOut <= p.target() + 3);
    TEST_ASSERT_TRUE(s.closeMs >= 3000 && s.closeMs <= 3020);
    TEST_ASSERT_TRUE(s.openMs >= 2980 && s.openMs <= 3020);   // counted from the first update
    TEST_ASSERT_EQUAL(0, p.endAt());                         // back at the inner end
    TEST_ASSERT_EQUAL(0, p.glimpses());
    TEST_ASSERT_FALSE(p.extraShort());
}

// Nothing in reach: never past maxPulses, back in, FAILED with NoCube. The jaws never closed.
void test_no_cube() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom = 100000;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::NoCube);
    TEST_ASSERT_TRUE(s.maxOut <= p.params().maxPulses + 3);
    TEST_ASSERT_EQUAL(0, s.closeMs);
    TEST_ASSERT_EQUAL(0, p.endAt());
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
    TEST_ASSERT_EQUAL(0, p.endAt());
}

// No inner end found (the arm keeps moving in): stop after phaseMaxMs, don't reach out blind.
void test_no_home() {
    Picker p = makePicker();
    Sim    s;
    s.innerStop = false;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::NoHome);
    TEST_ASSERT_FALSE(p.homed());
    TEST_ASSERT_TRUE(s.maxOut <= 300.0f + 1.0f);   // it never went out
    TEST_ASSERT_EQUAL(0, s.last.arm);
}

// Jaws known open: no open push, reaching starts as soon as the arm is home.
void test_skip_open() {
    Picker p = makePicker();
    Sim    s;
    s.pos = 0.0f;   // already in
    p.start(0, 0, false);
    uint32_t t = 0;
    Out o;
    while (p.phase() == Phase::Prep && t < 2000) {
        t += 10;
        o = p.update(0, t);
        TEST_ASSERT_EQUAL(0, o.grip);
    }
    TEST_ASSERT_TRUE(p.phase() == Phase::Reach);
    TEST_ASSERT_TRUE(t <= 200);   // stall time (150 ms) + one step
    TEST_ASSERT_TRUE(o.arm > 0);
}

// A cube seen near the OUT limit: EXTRA stops at maxPulses, never past it.
void test_extra_capped_at_limit() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom = 800;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_EQUAL(p.params().maxPulses, p.target());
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

// Stop: everything off at once, not active, Why = Stopped.
void test_stop() {
    Picker p = makePicker();
    p.start(100, 0);
    Out o = p.update(100, 10);
    TEST_ASSERT_TRUE(o.arm < 0);
    p.stop();
    TEST_ASSERT_FALSE(p.active());
    TEST_ASSERT_TRUE(p.why() == Why::Stopped);
    o = p.update(100, 20);
    TEST_ASSERT_EQUAL(0, o.arm);
    TEST_ASSERT_EQUAL(0, o.grip);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_picks_a_cube);
    RUN_TEST(test_no_cube);
    RUN_TEST(test_glimpse_then_cube);
    RUN_TEST(test_stuck_reaching);
    RUN_TEST(test_no_home);
    RUN_TEST(test_skip_open);
    RUN_TEST(test_extra_capped_at_limit);
    RUN_TEST(test_ignores_colour_near_home);
    RUN_TEST(test_stop);
    return UNITY_END();
}
