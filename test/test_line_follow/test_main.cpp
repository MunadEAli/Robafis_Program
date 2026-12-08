// Edge line-following tests (src/core/line_follow.h) - run on the PC with:  pio test -e test
#include <unity.h>
#include "core/line_follow.h"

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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_rescue_after_a_long_time_off_the_edge);
    RUN_TEST(test_rescue_never_weakens_a_strong_setting);
    RUN_TEST(test_second_rescue_stage_turns_hard);
    RUN_TEST(test_second_rescue_stage_alone);
    RUN_TEST(test_bias_grows_while_off_the_edge);
    RUN_TEST(test_bias_is_limited);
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
