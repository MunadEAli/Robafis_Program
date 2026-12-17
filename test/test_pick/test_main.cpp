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
    long     grabAt     = 0;        // > 0: after a side search, straight to here
    long     glimpseAt  = -1;       // one single reading of a cube colour here (stray), -1 = none
    bool     glimpsed   = false;
    float    stuckAt    = 1e9f;     // the arm cannot go farther out than this
    bool     frozen     = false;    // the arm does not move at all
    uint16_t jawsShutMs = 2700;     // how far the jaws are closed at the start (open time asked)
    uint32_t now        = 0;
    uint32_t closeMs    = 0;        // time the jaws were driven closed
    uint32_t openMs     = 0;        // time the jaws were driven open
    float    closedMin  = 1e9f;     // closest in while the jaws were closing
    float    closedFrom = -1.0f;    // farthest out while the jaws were closing
    float    maxOut     = -1e9f;    // farthest out
    bool     pushedIntoEnd = false; // driven IN while at the inner end
    float    minWhileIn = 1e9f;     // closest to the inner end while driven IN
    Out      last;

    Phase run(Picker& p, uint32_t maxMs = 60000) {
        if (grabAt > 0) p.grab(static_cast<long>(pos), now, grabAt, cube);
        else            p.start(static_cast<long>(pos), now, jawsShutMs);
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
            if (last.grip > 0 && pos > closedFrom) closedFrom = pos;
            if (last.grip > 0 && pos < closedMin) closedMin = pos;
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

// A cube known to be farther out than 350: the jaws open while the arm is already going out, fast; it waits at 350 for them.
void test_opens_while_reaching() {
    Picker p;
    Params q;
    q.clearPulses = 350;
    q.fastPwm     = 200;
    p.setParams(q);
    Sim s;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
    TEST_ASSERT_UINT32_WITHIN(20, 2700, s.openMs);
    TEST_ASSERT_TRUE(s.maxOut >= p.target() && s.maxOut <= p.target() + 3);   // slow again at the end
    TEST_ASSERT_TRUE(s.minWhileIn >= q.inPulses - 3);
    Picker r = makePicker();
    Sim    t;
    t.run(r);
    TEST_ASSERT_TRUE(s.now + 3500 < t.now);                                   // well over 3 s quicker
    s = Sim();
    s.jawsShutMs = 9000;                       // held for a long time: not "stuck", and never past 350 with closed jaws
    p.start(0, 0, 9000);
    Out  o;
    long pos = 0;
    for (uint32_t u = 10; u < 5000; u += 10) { pos += o.arm * 15 / 1000; o = p.update(pos, u); }
    TEST_ASSERT_TRUE(p.phase() == Phase::Reach && pos >= 350 && pos <= 353 && o.arm == 0 && o.grip < 0);
}

// Nothing in reach: never past maxPulses, back in (not into the end), FAILED with NoCube.
void test_no_cube() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom = 100000;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::NoCube);
    TEST_ASSERT_TRUE(s.maxOut <= p.params().maxPulses + 3);
    TEST_ASSERT_TRUE(s.closeMs >= 2680 && s.closeMs <= 2720);   // they close all the same...
    TEST_ASSERT_TRUE(s.closedMin >= p.params().maxPulses - 3);  // ...out there, before the arm comes in
    TEST_ASSERT_TRUE(p.gripped());
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
    TEST_ASSERT_TRUE(p.endAt() <= p.params().inPulses);
}

// 16 Dec: the cube at the edge of what the sensor sees. Seen once, nothing on the second look: the arm
// goes the extra way from the first sight and closes there.
void test_lost_on_second_look_still_grips() {
    Picker p = makePicker();
    Sim    s;
    s.cubeFrom  = 100000;   // never seen again
    s.glimpseAt = 400;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.unsure());
    TEST_ASSERT_TRUE(p.seen() == Colour::Red);   // the colour of the first sight
    TEST_ASSERT_TRUE(p.seenAt() >= 400 && p.seenAt() <= 440);
    TEST_ASSERT_TRUE(s.maxOut <= p.target() + 3);
    TEST_ASSERT_TRUE(s.closedFrom >= p.target() - 3);
    TEST_ASSERT_FALSE(s.pushedIntoEnd);
}

// No second reading at all (the sensor stopped answering): the first sight counts too.
void test_no_second_reading_still_grips() {
    Picker p = makePicker();
    p.start(0, 0, 0);
    uint32_t t   = 0;
    long     pos = 0;
    Out      o;
    while (p.active() && t < 60000) {
        t += 10;
        pos += o.arm * 15 / 1000;
        if (p.phase() == Phase::Reach && pos >= 300) p.colour(Colour::Blue, t);
        o = p.update(pos, t);
    }
    TEST_ASSERT_TRUE(p.phase() == Phase::Done);
    TEST_ASSERT_TRUE(p.unsure());
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue);
}

// The arm stops moving while reaching (blocked): back in, FAILED with Stuck.
void test_stuck_reaching() {
    Picker p = makePicker();
    Sim    s;
    s.stuckAt = 250.0f;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Failed);
    TEST_ASSERT_TRUE(p.why() == Why::Stuck);
    TEST_ASSERT_TRUE(s.closeMs >= 2680 && s.closeMs <= 2720);   // closed where it got stuck
    TEST_ASSERT_TRUE(s.closedMin >= 247.0f);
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
    TEST_ASSERT_FALSE(p.gripped());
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

// After a side search: out to the given place without looking, grip there, in. Never past the OUT limit.
void test_grab_after_side_search() {
    Picker p = makePicker();
    Sim    s;
    s.pos    = 520;
    s.grabAt = 750;
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_EQUAL_UINT32(0, s.openMs);
    TEST_ASSERT_FLOAT_WITHIN(5, 750, s.closedFrom);
    TEST_ASSERT_TRUE(p.seen() == Colour::Blue && p.gripped() && !p.capped());
    Sim far;
    far.pos    = 520;
    far.grabAt = 2000;
    TEST_ASSERT_TRUE(far.run(p) == Phase::Done);
    TEST_ASSERT_TRUE(p.capped() && far.maxOut <= p.params().maxPulses + 3);
}

// The sensor sees a cube colour while the arm is still in (the robot's own blue parts): ignored.
void test_ignores_colour_near_home() {
    Picker p = makePicker();
    Sim    s;
    s.glimpseAt = 0;   // one RED reading at once, at the inner end
    TEST_ASSERT_TRUE(s.run(p) == Phase::Done);
    TEST_ASSERT_FALSE(p.unsure());   // not even stopped for it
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
    TEST_ASSERT_TRUE(p.phase() == Phase::Done);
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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_picks_a_cube);
    RUN_TEST(test_opens_while_reaching);
    RUN_TEST(test_no_cube);
    RUN_TEST(test_lost_on_second_look_still_grips);
    RUN_TEST(test_no_second_reading_still_grips);
    RUN_TEST(test_stuck_reaching);
    RUN_TEST(test_starts_out_comes_in_first);
    RUN_TEST(test_cannot_come_in);
    RUN_TEST(test_skip_open);
    RUN_TEST(test_extra_capped_at_limit);
    RUN_TEST(test_grab_after_side_search);
    RUN_TEST(test_ignores_colour_near_home);
    RUN_TEST(test_opens_only_by_the_count);
    RUN_TEST(test_stuck_coming_in);
    RUN_TEST(test_stop);
    return UNITY_END();
}
