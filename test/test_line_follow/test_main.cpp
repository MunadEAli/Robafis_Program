// Edge line-following tests (src/core/line_follow.h) - run on the PC with:  pio test -e test
#include <unity.h>
#include "core/line_follow.h"
#include "core/line_gyro.h"
#include "core/line_turn.h"

using namespace linefollow;

void setUp() {}
void tearDown() {}

static const Eyes WW{false, false};
static const Eyes BW{true, false};    // left eye black
static const Eyes WB{false, true};    // right eye black
static const Eyes BB{true, true};

static Params params() {
    Params p;
    p.searchPwm   = 90;
    p.sweepPulses = 50;
    p.basePwm     = 100;
    p.softPwm     = 30;
    p.hardPwm     = 70;
    p.runMs       = 5000;
    p.lostMs      = 800;
    p.blackMs     = 600;
    p.maxTurnDeg  = 45.0f;
    return p;
}

// Feeds the same reading twice (5 ms apart) so the debounce accepts it; returns the 2nd output.
static Wheels feed(Follower& f, uint32_t& t, Eyes e, int32_t encL = 0, int32_t encR = 0, float hdg = 0.0f) {
    f.update(t, e, encL, encR, hdg);
    t += 5;
    const Wheels w = f.update(t, e, encL, encR, hdg);
    t += 5;
    return w;
}

// Starts with the line under the left eye: following begins at once.
static Follower followingLeftEdge(uint32_t& t) {
    Follower f(params());
    f.start(t, 0, 0);
    feed(f, t, BW);
    return f;
}

void test_starts_following_when_one_eye_sees_black() {
    uint32_t t = 1000;
    Follower f = followingLeftEdge(t);
    TEST_ASSERT_TRUE(f.phase() == Phase::Follow);
    TEST_ASSERT_TRUE(f.edge() == Edge::LineUnderLeftEye);
    const Wheels w = feed(f, t, BW);
    TEST_ASSERT_EQUAL_INT16(100, w.left);    // on the edge: straight
    TEST_ASSERT_EQUAL_INT16(100, w.right);

    Follower g(params());
    g.start(t, 0, 0);
    feed(g, t, WB);
    TEST_ASSERT_TRUE(g.edge() == Edge::LineUnderRightEye);
}

void test_search_sweeps_left_right_left_then_gives_up() {
    uint32_t t = 0;
    Follower f(params());
    f.start(t, 1000, 2000);                   // encoder counts need not start at 0
    Wheels w = feed(f, t, WW, 1000, 2000);
    TEST_ASSERT_TRUE(f.phase() == Phase::Search);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);            // spin left first

    w = feed(f, t, WW, 1000 - 49, 2000 + 49);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);            // not yet one sweep
    w = feed(f, t, WW, 1000 - 50, 2000 + 50);
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);            // one sweep left: now right

    w = feed(f, t, WW, 1000 - 50 + 99, 2000 + 50 - 99);
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);            // right sweep is twice as long
    w = feed(f, t, WW, 1000 + 50, 2000 - 50);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);            // back left, to the middle

    w = feed(f, t, WW, 1000, 2000);
    TEST_ASSERT_TRUE(f.phase() == Phase::Ended);
    TEST_ASSERT_TRUE(f.result() == Result::NoLine);
    TEST_ASSERT_EQUAL_INT16(0, w.left);
    TEST_ASSERT_EQUAL_INT16(0, w.right);
}

// With an IMU the sweep is measured in degrees of heading (+ = left), only counting the right way.
void test_search_sweep_by_heading() {
    uint32_t t = 0;
    Params p = params();
    p.sweepDeg = 15.0f;
    Follower f(p);
    f.start(t, 0, 0, 100.0f);
    Wheels w = feed(f, t, WW, 0, 0, 114.0f);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);   // 14 deg left: keep going left
    w = feed(f, t, WW, 999, 999, 114.5f);          // wheel pulses are ignored
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);
    w = feed(f, t, WW, 0, 0, 115.0f);              // 15 deg: now right, two sweeps
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);
    w = feed(f, t, WW, 0, 0, 117.0f);              // still drifting left after the switch: not counted
    w = feed(f, t, WW, 0, 0, 86.0f);               // 29 deg right of the switch point
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);
    w = feed(f, t, WW, 0, 0, 85.0f);               // 30 deg: back left, to the start
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);
    feed(f, t, WW, 0, 0, 100.0f);                  // 15 deg left: back at the start, nothing found
    TEST_ASSERT_TRUE(f.result() == Result::NoLine);
}

void test_search_finds_line_during_sweep() {
    uint32_t t = 0;
    Follower f(params());
    f.start(t, 0, 0);
    feed(f, t, WW, -20, 20);
    TEST_ASSERT_TRUE(f.phase() == Phase::Search);
    feed(f, t, WB, -30, 30);
    TEST_ASSERT_TRUE(f.phase() == Phase::Follow);
    TEST_ASSERT_TRUE(f.edge() == Edge::LineUnderRightEye);
}

// Munad's setup: the right eye rides on black. The other edge is passed over, not followed.
void test_search_only_accepts_the_wanted_edge() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge = Edge::LineUnderRightEye;
    Follower f(p);
    f.start(t, 0, 0);
    Wheels w = feed(f, t, BW, -5, 5);          // left eye on the line: wrong edge
    TEST_ASSERT_TRUE(f.phase() == Phase::Search);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);   // keeps spinning left, over the line
    feed(f, t, BB, -10, 10);
    TEST_ASSERT_TRUE(f.phase() == Phase::Search);
    w = feed(f, t, WB, -15, 15);               // right eye on the line: the wanted edge
    TEST_ASSERT_TRUE(f.phase() == Phase::Follow);
    TEST_ASSERT_TRUE(f.edge() == Edge::LineUnderRightEye);
    TEST_ASSERT_EQUAL_INT16(w.left, w.right);  // on the edge: straight
}

// Line under the left eye: the line is on the robot's left.
void test_steering_left_edge() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);

    Wheels w = feed(f, t, WW);                // drifted right, off the line: turn left (soft)
    TEST_ASSERT_TRUE(f.place() == Place::OffNear);
    TEST_ASSERT_EQUAL_INT16(70, w.left);
    TEST_ASSERT_EQUAL_INT16(130, w.right);

    w = feed(f, t, BW);                        // back on the edge
    TEST_ASSERT_TRUE(f.place() == Place::OnEdge);
    TEST_ASSERT_EQUAL_INT16(w.left, w.right);

    w = feed(f, t, BB);                        // onto the line: turn right (soft)
    TEST_ASSERT_TRUE(f.place() == Place::OnLine);
    TEST_ASSERT_EQUAL_INT16(130, w.left);
    TEST_ASSERT_EQUAL_INT16(70, w.right);

    w = feed(f, t, WB);                        // crossed: turn right (hard)
    TEST_ASSERT_TRUE(f.place() == Place::Crossed);
    TEST_ASSERT_EQUAL_INT16(170, w.left);
    TEST_ASSERT_EQUAL_INT16(30, w.right);

    w = feed(f, t, WW);                        // past the line: still turn right (hard), not left
    TEST_ASSERT_TRUE(f.place() == Place::OffFar);
    TEST_ASSERT_EQUAL_INT16(170, w.left);
    TEST_ASSERT_EQUAL_INT16(30, w.right);

    feed(f, t, WB);
    feed(f, t, BB);
    w = feed(f, t, BW);
    w = feed(f, t, WW);                        // came back to our side: W W is near again
    TEST_ASSERT_TRUE(f.place() == Place::OffNear);
    TEST_ASSERT_TRUE(w.right > w.left);
}

// Line under the right eye: everything mirrored.
void test_steering_right_edge() {
    uint32_t t = 0;
    Follower f(params());
    f.start(t, 0, 0);
    feed(f, t, WB);
    Wheels w = feed(f, t, WW);                 // off on our side (left of the line): turn right
    TEST_ASSERT_EQUAL_INT16(130, w.left);
    TEST_ASSERT_EQUAL_INT16(70, w.right);
    w = feed(f, t, BB);                        // onto the line: turn left
    TEST_ASSERT_EQUAL_INT16(70, w.left);
    TEST_ASSERT_EQUAL_INT16(130, w.right);
    w = feed(f, t, BW);                        // crossed: turn left hard
    TEST_ASSERT_TRUE(f.place() == Place::Crossed);
    TEST_ASSERT_EQUAL_INT16(30, w.left);
    TEST_ASSERT_EQUAL_INT16(170, w.right);
}

// Munad's robot: eyes farther apart than the line, right eye rides the line's outer (right) edge.
void test_wide_eyes_right_eye_zigzag() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge = Edge::LineUnderRightEye;
    p.eyesWide = true;
    Follower f(p);
    f.start(t, 0, 0);

    Wheels w = feed(f, t, WB);                 // right eye on the line: turn left (towards the left eye)
    TEST_ASSERT_TRUE(f.place() == Place::OnEdge);
    TEST_ASSERT_EQUAL_INT16(70, w.left);
    TEST_ASSERT_EQUAL_INT16(130, w.right);

    // Run 1 on 4 Dec: the right eye slid off the line's outer edge. Both white must turn
    // RIGHT, back towards the line (the old zig-zag turned left here and lost it).
    w = feed(f, t, WW);
    TEST_ASSERT_TRUE(f.place() == Place::OffNear);
    TEST_ASSERT_EQUAL_INT16(130, w.left);
    TEST_ASSERT_EQUAL_INT16(70, w.right);

    // Wrong guess: the line was between the eyes. Turning right brings it under the LEFT eye.
    w = feed(f, t, BW);                        // caught: hard left
    TEST_ASSERT_TRUE(f.place() == Place::Crossed);
    TEST_ASSERT_EQUAL_INT16(30, w.left);
    TEST_ASSERT_EQUAL_INT16(170, w.right);

    w = feed(f, t, WW);                        // line between the eyes, coming back: still hard left
    TEST_ASSERT_TRUE(f.place() == Place::OffFar);
    TEST_ASSERT_EQUAL_INT16(30, w.left);

    w = feed(f, t, WB);                        // right eye back on the line
    TEST_ASSERT_TRUE(f.place() == Place::OnEdge);
    TEST_ASSERT_TRUE(w.left < w.right);

    for (int k = 0; k < 100; ++k) {            // 4 s of zig-zag: no stop
        feed(f, t, WW);
        feed(f, t, WB);
    }
    TEST_ASSERT_TRUE(f.active());
}

void test_single_glitch_is_ignored() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    f.update(t, WW, 0, 0, 0.0f);               // one odd reading
    t += 5;
    const Wheels w = f.update(t, BW, 0, 0, 0.0f);
    TEST_ASSERT_TRUE(f.place() == Place::OnEdge);
    TEST_ASSERT_EQUAL_INT16(w.left, w.right);
}

void test_line_lost_stops() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    feed(f, t, WW);                             // white since about t
    const uint32_t whiteFrom = t - 5;
    while (t - whiteFrom < 790) feed(f, t, WW);
    TEST_ASSERT_TRUE(f.active());
    while (t - whiteFrom < 820) feed(f, t, WW);
    TEST_ASSERT_TRUE(f.phase() == Phase::Ended);
    TEST_ASSERT_TRUE(f.result() == Result::Lost);
    const Wheels w = f.update(t, WW, 0, 0, 0.0f);
    TEST_ASSERT_EQUAL_INT16(0, w.left);
    TEST_ASSERT_EQUAL_INT16(0, w.right);
}

void test_black_too_long_stops() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    for (int i = 0; i < 70; ++i) feed(f, t, BB);   // 700 ms on black
    TEST_ASSERT_TRUE(f.result() == Result::OnBlack);
}

void test_short_excursions_do_not_stop() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    for (int k = 0; k < 20; ++k) {                // 4 s of wobbling around the edge
        for (int i = 0; i < 5; ++i) feed(f, t, WW);
        for (int i = 0; i < 5; ++i) feed(f, t, BW);
        for (int i = 0; i < 5; ++i) feed(f, t, BB);
        for (int i = 0; i < 5; ++i) feed(f, t, BW);
    }
    TEST_ASSERT_TRUE(f.active());
}

void test_time_up() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    while (f.active() && t < 6000) feed(f, t, BW);
    TEST_ASSERT_TRUE(f.result() == Result::TimeUp);
    TEST_ASSERT_UINT32_WITHIN(15, 5000, f.followMs());
    TEST_ASSERT_UINT32_WITHIN(15, 5000, f.msIn(Place::OnEdge));
}

void test_turning_too_much_stops() {
    uint32_t t = 0;
    Follower f(params());
    f.start(t, 0, 0);
    feed(f, t, BW, 0, 0, 10.0f);               // following starts at heading 10
    feed(f, t, BW, 0, 0, 50.0f);               // 40 deg: still fine
    TEST_ASSERT_TRUE(f.active());
    feed(f, t, BW, 0, 0, -40.0f);              // 50 deg the other way
    TEST_ASSERT_TRUE(f.result() == Result::TurnedTooMuch);

    Params p = params();
    p.maxTurnDeg = 0.0f;                       // check switched off (no IMU)
    Follower g(p);
    g.start(t, 0, 0);
    feed(g, t, BW, 0, 0, 0.0f);
    feed(g, t, BW, 0, 0, 170.0f);
    TEST_ASSERT_TRUE(g.active());
}

void test_stop_and_time_accounting() {
    uint32_t t = 0;
    Follower f = followingLeftEdge(t);
    for (int i = 0; i < 10; ++i) feed(f, t, BW);   // 100 ms
    for (int i = 0; i < 10; ++i) feed(f, t, BB);   // 100 ms
    f.stop(t);
    TEST_ASSERT_TRUE(f.result() == Result::Stopped);
    TEST_ASSERT_FALSE(f.active());
    const uint32_t sum = f.msIn(Place::OffNear) + f.msIn(Place::OnEdge) + f.msIn(Place::OnLine) +
                         f.msIn(Place::Crossed) + f.msIn(Place::OffFar);
    TEST_ASSERT_EQUAL_UINT32(f.followMs(), sum);
    TEST_ASSERT_UINT32_WITHIN(10, 100, f.msIn(Place::OnLine));
}

void test_pwm_is_clamped() {
    uint32_t t = 0;
    Params p = params();
    p.basePwm = 220;
    p.hardPwm = 100;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, BW);
    const Wheels w = feed(f, t, WB);           // crossed: 220 + 100 would be 320
    TEST_ASSERT_EQUAL_INT16(255, w.left);
    TEST_ASSERT_EQUAL_INT16(120, w.right);
}

// Learned bias (8 Dec): right eye on the line, eyes wider than the line, soft 30, base 100.
static Follower biasFollower(uint32_t& t, float perS, int16_t maxPwm) {
    Params p = params();
    p.wantEdge    = Edge::LineUnderRightEye;
    p.eyesWide    = true;
    p.biasPwmPerS = perS;
    p.biasMaxPwm  = maxPwm;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, WB);
    return f;
}

void test_bias_grows_while_off_the_edge() {
    uint32_t t = 0;
    Follower f = biasFollower(t, 10.0f, 10);
    Wheels w{0, 0};
    for (int i = 0; i < 50; ++i) w = feed(f, t, WW);   // 0.5 s off the edge: bias about +5
    TEST_ASSERT_TRUE(f.place() == Place::OffNear);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5.0f, f.bias());
    TEST_ASSERT_INT_WITHIN(1, 135, w.left);             // turn right: soft 30 + bias 5
    TEST_ASSERT_INT_WITHIN(1, 65, w.right);

    for (int i = 0; i < 100; ++i) w = feed(f, t, WB);  // 1 s on the edge: bias about -5
    TEST_ASSERT_FLOAT_WITHIN(0.3f, -5.0f, f.bias());
    TEST_ASSERT_INT_WITHIN(1, 65, w.left);              // turn left: soft 30 + 5
    TEST_ASSERT_INT_WITHIN(1, 135, w.right);
}

void test_bias_is_limited() {
    uint32_t t = 0;
    Follower f = biasFollower(t, 50.0f, 10);
    Wheels w{0, 0};
    for (int i = 0; i < 40; ++i) w = feed(f, t, WW);   // would be +20 after 0.4 s
    TEST_ASSERT_EQUAL_FLOAT(10.0f, f.bias());
    TEST_ASSERT_EQUAL_INT16(140, w.left);
    TEST_ASSERT_EQUAL_INT16(60, w.right);
}

void test_bias_learns_faster_off_the_edge_than_on_it() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge       = Edge::LineUnderLeftEye;
    p.eyesWide       = true;
    p.biasPwmPerS    = 10.0f;
    p.biasMaxPwm     = 10;
    p.edgeBiasWeight = 0.30f;
    Follower f(p);
    f.start(t, 0, 0);

    for (int i = 0; i < 50; ++i) feed(f, t, BW);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -1.5f, f.bias());
    TEST_ASSERT_TRUE(f.place() == Place::OnEdge);

    for (int i = 0; i < 50; ++i) feed(f, t, WW);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 3.5f, f.bias());
    TEST_ASSERT_TRUE(f.place() == Place::OffNear);

    const Wheels w = f.update(t + p.lostMs, WW, 0, 0);
    TEST_ASSERT_TRUE(f.result() == Result::Lost);
    TEST_ASSERT_EQUAL_INT16(0, w.left);
    TEST_ASSERT_EQUAL_INT16(0, w.right);
}

void test_bias_stays_small_when_the_zigzag_is_even() {
    uint32_t t = 0;
    Follower f = biasFollower(t, 10.0f, 10);
    for (int k = 0; k < 10; ++k) {                     // 0.1 s on, 0.1 s off, for 2 s
        for (int i = 0; i < 10; ++i) feed(f, t, WB);
        for (int i = 0; i < 10; ++i) feed(f, t, WW);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, f.bias());
}

void test_bias_starts_at_zero_on_every_run() {
    uint32_t t = 0;
    Follower f = biasFollower(t, 50.0f, 10);
    for (int i = 0; i < 40; ++i) feed(f, t, WW);
    TEST_ASSERT_TRUE(f.bias() > 9.0f);
    f.start(t, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.bias());
}

// Rescue (8 Dec): white on our side for 200 ms or more -> the correction becomes 45 (soft 30).
void test_rescue_after_a_long_time_off_the_edge() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge  = Edge::LineUnderRightEye;
    p.eyesWide  = true;
    p.rescueMs  = 200;
    p.rescuePwm = 45;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, WB);
    Wheels w{0, 0};
    for (int i = 0; i < 15; ++i) w = feed(f, t, WW);   // 0.15 s off: still soft
    TEST_ASSERT_EQUAL_INT16(130, w.left);
    TEST_ASSERT_EQUAL_INT16(70, w.right);
    for (int i = 0; i < 10; ++i) w = feed(f, t, WW);   // 0.25 s off: rescue
    TEST_ASSERT_EQUAL_INT16(145, w.left);
    TEST_ASSERT_EQUAL_INT16(55, w.right);

    for (int i = 0; i < 50; ++i) w = feed(f, t, WB);   // a long time ON the edge: no rescue there
    TEST_ASSERT_EQUAL_INT16(70, w.left);
    TEST_ASSERT_EQUAL_INT16(130, w.right);
    w = feed(f, t, WW);                                // back off the edge: soft again at first
    TEST_ASSERT_EQUAL_INT16(130, w.left);
}

// Second stage: still off after 400 ms -> the hard correction (70).
void test_second_rescue_stage_turns_hard() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge  = Edge::LineUnderRightEye;
    p.eyesWide  = true;
    p.rescueMs  = 200;
    p.rescuePwm = 45;
    p.rescue2Ms = 400;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, WB);
    Wheels w{0, 0};
    for (int i = 0; i < 35; ++i) w = feed(f, t, WW);   // 0.35 s off: first stage
    TEST_ASSERT_EQUAL_INT16(145, w.left);
    for (int i = 0; i < 10; ++i) w = feed(f, t, WW);   // 0.45 s off: hard
    TEST_ASSERT_EQUAL_INT16(170, w.left);
    TEST_ASSERT_EQUAL_INT16(30, w.right);
    w = feed(f, t, WB);                                // back on the edge: soft again
    TEST_ASSERT_EQUAL_INT16(70, w.left);
    TEST_ASSERT_EQUAL_INT16(130, w.right);
}

// The second stage works without the first.
void test_second_rescue_stage_alone() {
    uint32_t t = 0;
    Params p = params();
    p.wantEdge  = Edge::LineUnderRightEye;
    p.eyesWide  = true;
    p.rescue2Ms = 400;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, WB);
    Wheels w{0, 0};
    for (int i = 0; i < 35; ++i) w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(130, w.left);
    for (int i = 0; i < 10; ++i) w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(170, w.left);
}

void test_rescue_never_weakens_a_strong_setting() {
    uint32_t t = 0;
    Params p = params();                               // soft 30
    p.wantEdge  = Edge::LineUnderRightEye;
    p.eyesWide  = true;
    p.rescueMs  = 200;
    p.rescuePwm = 25;
    Follower f(p);
    f.start(t, 0, 0);
    feed(f, t, WB);
    Wheels w{0, 0};
    for (int i = 0; i < 30; ++i) w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(130, w.left);              // still 30, not 25
}

void test_settled_steering_preserves_recovery_and_stop() {
    Params p = params();
    p.eyesWide       = true;
    p.softPwm        = 10;
    p.hardPwm        = 50;
    p.settleMs       = 700;
    p.settledSoftPwm = 5;
    p.rescueMs       = 200;
    p.rescuePwm      = 25;
    p.rescue2Ms      = 400;
    Follower f(p);
    uint32_t t = 1000;
    f.start(t, 0, 0);
    Wheels w = feed(f, t, BW);
    TEST_ASSERT_EQUAL_INT16(110, w.left);
    t = 1700;
    w = feed(f, t, BW);
    TEST_ASSERT_EQUAL_INT16(105, w.left);
    TEST_ASSERT_EQUAL_INT16(95, w.right);
    w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(95, w.left);
    TEST_ASSERT_EQUAL_INT16(105, w.right);
    t = 1910;
    w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(75, w.left);
    t = 2110;
    w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(50, w.left);
    w = feed(f, t, BW);
    TEST_ASSERT_EQUAL_INT16(110, w.left);
    t = 2830;
    w = feed(f, t, BW);
    TEST_ASSERT_EQUAL_INT16(105, w.left);
    w = feed(f, t, WB);
    TEST_ASSERT_EQUAL_INT16(150, w.left);
    feed(f, t, WW);
    t += p.lostMs;
    w = feed(f, t, WW);
    TEST_ASSERT_FALSE(f.active());
    TEST_ASSERT_EQUAL_INT16(0, w.left);
    TEST_ASSERT_EQUAL_INT16(0, w.right);
}

static LineTurn spinning() {
    LineTurn turn;
    turn.start(0);
    TEST_ASSERT_EQUAL_INT16(0, turn.update(100, 0, 0, BW).left);
    auto w = turn.update(250, 0, 0, BW);
    TEST_ASSERT_TRUE(w.left < 0 && w.right > 0);
    turn.update(400, -50, 50, WW);
    return turn;
}

void test_turn_ignores_early_black_and_verifies_after_coast() {
    auto turn = spinning();
    turn.update(500, -100, 100, BW);
    TEST_ASSERT_TRUE(turn.update(505, -101, 101, BW).left < 0);
    const int32_t n = cfg::LINE_TURN_MIN + 40;
    TEST_ASSERT_TRUE(turn.update(1300, -n, n, BW).left < 0);
    TEST_ASSERT_EQUAL_INT16(0, turn.update(1305, -n - 1, n + 1, BW).left);
    auto overshoot = turn;
    turn.update(1600, -n - 5, n + 5, BW);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Aligned);
    // Rolled past the stripe: turns slowly back (it was a left turn, so to the right) until it has it.
    overshoot.update(1600, -n - 10, n + 10, WW);
    TEST_ASSERT_TRUE(overshoot.state() == LineTurn::State::Back);
    auto lost = overshoot;
    auto w = overshoot.update(1605, -n - 10, n + 10, WW);
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);
    overshoot.update(1700, -n - 2, n + 2, BW);
    TEST_ASSERT_EQUAL_INT16(0, overshoot.update(1705, -n - 2, n + 2, BW).left);
    overshoot.update(2000, -n, n, BW);
    TEST_ASSERT_TRUE(overshoot.state() == LineTurn::State::Aligned);
    TEST_ASSERT_EQUAL_UINT8(1, overshoot.backs());
    // Not there either: gives up.
    lost.update(1700, -n, n, WW);
    TEST_ASSERT_EQUAL_INT16(0, lost.update(1600 + cfg::LINE_TURN_BACK_MS, -n + 8, n - 8, WW).left);
    TEST_ASSERT_TRUE(lost.state() == LineTurn::State::Missed);
}

void test_turn_missing_line_and_stuck_sensor() {
    auto turn = spinning();
    const int32_t n = cfg::LINE_TURN_LIMIT;
    TEST_ASSERT_EQUAL_INT16(0, turn.update(1800, -n, n, WW).right);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Missed);
    turn.start(2000);
    turn.update(2250, 0, 0, BW);
    turn.update(3500, -n + 10, n - 10, BW);
    turn.update(3505, -n + 8, n - 8, BW);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Spin);
    turn.update(3600, -n, n, BW);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Missed);
}

void test_turn_faults_and_cancel() {
    auto turn = spinning();
    TEST_ASSERT_EQUAL_INT16(0, turn.update(700, -130, 50, WW).left);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Fault);
    turn = spinning();
    turn.update(4000, -100, 100, WW);
    TEST_ASSERT_TRUE(turn.state() == LineTurn::State::Fault);
    turn = spinning();
    turn.cancel();
    TEST_ASSERT_FALSE(turn.active());
    TEST_ASSERT_EQUAL_INT16(0, turn.update(500, -70, 70, WW).right);
}

void test_gyro_turn_requires_valid_angle_and_stripe() {
    LineTurn t;
    t.start(0, true);
    TEST_ASSERT_EQUAL_INT16(0, t.update(100, 0, 0, BW, 90, false).right);
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Brake);
    t.update(250, 0, 0, BW, 90, true);
    t.update(400, -50, 50, WW, 110, true);
    t.update(1200, -330, 330, BW, 230, true);
    TEST_ASSERT_EQUAL_INT16(cfg::TURN_SLOW_PWM, t.update(1205, -331, 331, BW, 231, true).right);
    auto stale = t, missed = t;
    TEST_ASSERT_EQUAL_INT16(0, stale.update(1210, -332, 332, WW, 242, false).right);
    TEST_ASSERT_TRUE(stale.state() == LineTurn::State::Fault);
    missed.update(1500, -410, 410, WW, 296, true);
    TEST_ASSERT_TRUE(missed.state() == LineTurn::State::Missed);
    t.update(1400, -380, 380, BW, 268, true);
    TEST_ASSERT_EQUAL_INT16(0, t.update(1405, -381, 381, BW, 269, true).right);
    t.update(1700, -384, 384, BW, 271, true);
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Aligned);
    TEST_ASSERT_EQUAL_FLOAT(181.0f, t.angle(271));
}

// Turning right: heading and encoders run the other way, the right eye meets the stripe first.
void test_turn_right_onto_stripe() {
    LineTurn t;
    t.start(0, true, false);
    auto w = t.update(250, 0, 0, BW, 10, true);
    TEST_ASSERT_TRUE(w.left > 0 && w.right < 0);
    t.update(400, 50, -50, WW, -10, true);
    t.update(900, 200, -200, BW, -80, true);             // a zone border: too early to count
    t.update(905, 201, -201, BW, -81, true);
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Spin);
    w = t.update(1200, 340, -340, WB, -156, true);       // right eye first: goes on, slowly
    TEST_ASSERT_EQUAL_INT16(cfg::TURN_SLOW_PWM, w.left);
    TEST_ASSERT_EQUAL_INT16(-cfg::TURN_SLOW_PWM, w.right);
    t.update(1300, 350, -350, BW, -160, true);
    TEST_ASSERT_EQUAL_INT16(0, t.update(1305, 351, -351, BW, -161, true).left);
    t.update(1600, 353, -353, BW, -162, true);
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Aligned);
    TEST_ASSERT_EQUAL_FLOAT(172.0f, t.angle(-162));

    t.start(2000, true, false);                          // turns the wrong way: stops
    t.update(2250, 0, 0, BW, 0, true);
    t.update(2400, -30, 30, WW, 15, true);
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Fault);
}

void test_damping_direction_limits_and_recovery() {
    Params p = params();
    p.settleMs = 700;
    Follower f(p);
    uint32_t t = 0;
    f.start(t, 0, 0);
    Wheels w = feed(f, t, BW);
    YawDamper d;
    d.sample(100);
    TEST_ASSERT_EQUAL_INT16(w.left, d.apply(w, f, 500).left);
    TEST_ASSERT_EQUAL_INT16(w.left + 4, d.apply(w, f, 800).left);
    TEST_ASSERT_EQUAL_INT16(w.right - 4, d.apply(w, f, 800).right);
    d.reset();
    d.sample(-100);
    TEST_ASSERT_EQUAL_INT16(w.left - 4, d.apply(w, f, 800).left);
    w = feed(f, t, WW);
    TEST_ASSERT_EQUAL_INT16(w.left, d.apply(w, f, 800).left);
}

static Params localSeek(bool gyro = true) {
    auto p = params();
    p.wantEdge    = Edge::LineUnderLeftEye;
    p.seekMs      = cfg::LINE_SEEK_MS;
    p.seekHoldMs  = cfg::LINE_SEEK_HOLD_MS;
    p.sweepDeg    = gyro ? cfg::LINE_SEEK_DEG : 0.0f;
    p.sweepPulses = 17;
    p.searchPwm   = cfg::LINE_SEEK_PWM;
    return p;
}

void test_seek_confirms_edge_then_starts_timer() {
    auto p = localSeek();
    Follower f(p);
    f.start(0, 0, 0, 90);
    TEST_ASSERT_TRUE(f.update(0, WW, 0, 0, 90).left < 0);
    TEST_ASSERT_TRUE(f.update(100, WB, 0, 0, 98).left > 0);
    TEST_ASSERT_TRUE(f.update(105, WB, 0, 0, 98).left > 0);
    f.update(150, BW, 0, 0, 95);
    TEST_ASSERT_EQUAL(0, f.update(155, BW, 0, 0, 95).left);
    TEST_ASSERT_EQUAL(0, f.update(190, BW, 0, 0, 95).right);
    TEST_ASSERT_TRUE(f.update(195, BW, 0, 0, 95).left > 0);
    TEST_ASSERT_EQUAL(0, f.followMs());
    f.update(195 + p.runMs, BW, 0, 0, 95);
    TEST_ASSERT_TRUE(f.result() == Result::TimeUp);
}

void test_wide_sweep_holds_on_stripe_before_driving() {
    auto p = params();
    p.wantEdge   = Edge::LineUnderLeftEye;
    p.eyesWide   = true;
    p.seekHoldMs = cfg::LINE_SEEK_HOLD_MS;
    Follower f(p);
    f.start(0, 0, 0);
    TEST_ASSERT_TRUE(f.update(0, WW, 0, 0).left < 0);
    f.update(50, BW, 10, -10);
    TEST_ASSERT_EQUAL_INT16(0, f.update(55, BW, 11, -11).left);
    TEST_ASSERT_EQUAL_INT16(0, f.update(90, BW, 12, -12).right);
    TEST_ASSERT_TRUE(f.phase() == Phase::Search);
    TEST_ASSERT_TRUE(f.update(95, BW, 12, -12).left > 0);
    TEST_ASSERT_TRUE(f.phase() == Phase::Follow);
}

static Params smartSweepParams() {
    auto p = params();
    p.wantEdge        = Edge::LineUnderLeftEye;
    p.eyesWide        = true;
    p.searchPwm       = cfg::FOLLOW_SEARCH_PWM;
    p.finePwm         = cfg::FOLLOW_SEARCH_FINE_PWM;
    p.seekHoldMs      = 0;
    p.sweepDeg        = cfg::FOLLOW_SWEEP_DEG;
    p.eyeGapDeg       = cfg::FOLLOW_EYE_GAP_DEG;
    p.searchTimeoutMs = cfg::FOLLOW_SEARCH_TIMEOUT_MS;
    return p;
}

void test_smart_sweep_hands_off_on_hit_and_homes_back_on_overshoot() {
    Follower f(smartSweepParams());
    f.start(0, 0, 0, 0.0f);
    // Sweeps left at searchPwm.
    Wheels w = f.update(0, WW, 0, 0, 0.0f);
    TEST_ASSERT_EQUAL_INT16(-cfg::FOLLOW_SEARCH_PWM, w.left);
    TEST_ASSERT_EQUAL_INT16(cfg::FOLLOW_SEARCH_PWM, w.right);
    // Left sensor hits black (BW) at +17.5 deg -> immediately hands off to forward line following!
    f.update(100, BW, 0, 0, 17.5f);
    w = f.update(105, BW, 0, 0, 17.5f);
    TEST_ASSERT_TRUE(f.phase() == Phase::Follow);
    TEST_ASSERT_TRUE(w.left > 0 && w.right > 0);

    // Both eyes on black: the wanted (left) eye is on the stripe, so following starts at once.
    Follower f2(smartSweepParams());
    f2.start(0, 0, 0, 0.0f);
    f2.update(0, WW, 0, 0, 0.0f);
    f2.update(50, BB, 0, 0, 17.5f);
    f2.update(55, BB, 0, 0, 17.5f);
    TEST_ASSERT_TRUE(f2.phase() == Phase::Follow);

    // Overshoot: only the right eye saw the stripe, at +22.5 deg, so the left eye's angle is +17.5
    // (FOLLOW_EYE_GAP_DEG): creeps back right, also over white, until the left eye sees the stripe.
    Follower f3(smartSweepParams());
    f3.start(0, 0, 0, 0.0f);
    f3.update(0, WW, 0, 0, 0.0f);
    f3.update(50, WB, 0, 0, 22.5f);
    f3.update(55, WB, 0, 0, 22.5f);
    f3.update(80, WW, 0, 0, 22.0f);
    w = f3.update(85, WW, 0, 0, 22.0f);
    TEST_ASSERT_EQUAL_INT16(cfg::FOLLOW_SEARCH_FINE_PWM, w.left);
    TEST_ASSERT_EQUAL_INT16(-cfg::FOLLOW_SEARCH_FINE_PWM, w.right);
    f3.update(120, BW, 0, 0, 17.5f);
    w = f3.update(125, BW, 0, 0, 17.5f);
    TEST_ASSERT_TRUE(f3.phase() == Phase::Follow);
    TEST_ASSERT_TRUE(w.left > 0 && w.right > 0);
}

void test_smart_sweep_right_sensor_slows_down_when_sweeping_right() {
    Follower f(smartSweepParams());
    f.start(0, 0, 0, 0.0f);
    f.update(0, WW, 0, 0, 0.0f);
    // Finish left sweep leg (+25 deg) so it starts sweeping right.
    Wheels w = f.update(200, WW, 0, 0, 26.0f);
    TEST_ASSERT_EQUAL_INT16(cfg::FOLLOW_SEARCH_PWM, w.left);
    // Right sensor (leading sensor when sweeping right) spots black at -12.0 deg -> drops to finePwm right.
    f.update(400, WB, 0, 0, -12.0f);
    w = f.update(405, WB, 0, 0, -12.0f);
    TEST_ASSERT_EQUAL_INT16(cfg::FOLLOW_SEARCH_FINE_PWM, w.left);
    TEST_ASSERT_EQUAL_INT16(-cfg::FOLLOW_SEARCH_FINE_PWM, w.right);
    // Even if WW appears briefly in the gap between eyes, it keeps creeping right toward -17.0 deg.
    f.update(420, WW, 0, 0, -14.0f);
    w = f.update(425, WW, 0, 0, -14.0f);
    TEST_ASSERT_EQUAL_INT16(cfg::FOLLOW_SEARCH_FINE_PWM, w.left);
    TEST_ASSERT_EQUAL_INT16(-cfg::FOLLOW_SEARCH_FINE_PWM, w.right);
}

void test_seek_overshoot_timeout_and_cancel() {
    Follower f(localSeek());
    f.start(0, 0, 0);
    TEST_ASSERT_EQUAL(0, f.update(0, BW, 0, 0).left);
    f.update(5, WW, 0, 0);
    TEST_ASSERT_TRUE(f.update(10, WW, 0, 0).left < 0);
    TEST_ASSERT_EQUAL(0, f.update(cfg::LINE_SEEK_MS, WW, 0, 0).left);
    TEST_ASSERT_TRUE(f.result() == Result::NoLine);
    f.start(0, 0, 0);
    f.update(0, WW, 0, 0);
    f.stop(100);
    TEST_ASSERT_EQUAL(0, f.update(110, BW, 0, 0).right);
    TEST_ASSERT_TRUE(f.result() == Result::Stopped);
}

void test_seek_returns_to_center_and_stops() {
    Follower g(localSeek());
    g.start(0, 0, 0, 120);
    TEST_ASSERT_TRUE(g.update(0, WW, 0, 0, 120).left < 0);
    TEST_ASSERT_TRUE(g.update(100, WW, 0, 0, 128).left > 0);
    TEST_ASSERT_TRUE(g.update(300, WW, 0, 0, 112).left < 0);
    TEST_ASSERT_EQUAL(0, g.update(400, WW, 0, 0, 120).left);
    TEST_ASSERT_TRUE(g.result() == Result::NoLine);
    Follower e(localSeek(false));
    e.start(0, 0, 0);
    TEST_ASSERT_TRUE(e.update(0, WW, 0, 0).left < 0);
    TEST_ASSERT_TRUE(e.update(100, WW, 17, -17).left > 0);
    TEST_ASSERT_TRUE(e.update(200, WW, 0, 0).left > 0);
    TEST_ASSERT_TRUE(e.update(300, WW, -17, 17).left < 0);
    TEST_ASSERT_EQUAL(0, e.update(400, WW, 0, 0).right);
    TEST_ASSERT_TRUE(e.result() == Result::NoLine);
    e.start(0, 0, 0);
    TEST_ASSERT_EQUAL(0, e.update(0, BB, 0, 0).left);
    TEST_ASSERT_TRUE(e.result() == Result::NoLine);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_seek_confirms_edge_then_starts_timer);
    RUN_TEST(test_wide_sweep_holds_on_stripe_before_driving);
    RUN_TEST(test_smart_sweep_hands_off_on_hit_and_homes_back_on_overshoot);
    RUN_TEST(test_smart_sweep_right_sensor_slows_down_when_sweeping_right);
    RUN_TEST(test_seek_overshoot_timeout_and_cancel);
    RUN_TEST(test_seek_returns_to_center_and_stops);
    RUN_TEST(test_gyro_turn_requires_valid_angle_and_stripe);
    RUN_TEST(test_turn_right_onto_stripe);
    RUN_TEST(test_damping_direction_limits_and_recovery);
    RUN_TEST(test_turn_ignores_early_black_and_verifies_after_coast);
    RUN_TEST(test_turn_missing_line_and_stuck_sensor);
    RUN_TEST(test_turn_faults_and_cancel);
    RUN_TEST(test_settled_steering_preserves_recovery_and_stop);
    RUN_TEST(test_rescue_after_a_long_time_off_the_edge);
    RUN_TEST(test_rescue_never_weakens_a_strong_setting);
    RUN_TEST(test_second_rescue_stage_turns_hard);
    RUN_TEST(test_second_rescue_stage_alone);
    RUN_TEST(test_bias_grows_while_off_the_edge);
    RUN_TEST(test_bias_is_limited);
    RUN_TEST(test_bias_learns_faster_off_the_edge_than_on_it);
    RUN_TEST(test_bias_stays_small_when_the_zigzag_is_even);
    RUN_TEST(test_bias_starts_at_zero_on_every_run);
    RUN_TEST(test_starts_following_when_one_eye_sees_black);
    RUN_TEST(test_search_sweeps_left_right_left_then_gives_up);
    RUN_TEST(test_search_sweep_by_heading);
    RUN_TEST(test_search_finds_line_during_sweep);
    RUN_TEST(test_search_only_accepts_the_wanted_edge);
    RUN_TEST(test_steering_left_edge);
    RUN_TEST(test_steering_right_edge);
    RUN_TEST(test_wide_eyes_right_eye_zigzag);
    RUN_TEST(test_single_glitch_is_ignored);
    RUN_TEST(test_line_lost_stops);
    RUN_TEST(test_black_too_long_stops);
    RUN_TEST(test_short_excursions_do_not_stop);
    RUN_TEST(test_time_up);
    RUN_TEST(test_turning_too_much_stops);
    RUN_TEST(test_stop_and_time_accounting);
    RUN_TEST(test_pwm_is_clamped);
    return UNITY_END();
}
