// Gripper alignment tests (src/core/align.h) - run on the PC with:  pio test -e test
// A simple simulated robot: with power it speeds up towards 0.17 cm/s per PWM (time constant 0.1 s);
// without power it slows down at 60 cm/s^2, so it rolls on ~3.7 cm from line-following speed
// (21 cm/s) and ~0.6 cm from the slow end of a move (PWM 50). Below deadPwm the motors don't turn.
#include <unity.h>
#include "core/align.h"

using namespace align;

void setUp() {}
void tearDown() {}

struct SimRobot {
    float pos = 0.0f;       // cm driven, + = forward
    float vel = 0.0f;       // cm/s
    float deadPwm = 0.0f;   // smaller requests don't turn the motors
    bool  blocked = false;  // wheels can't turn
    void step(int16_t request, float dt) {
        const float r = static_cast<float>(request);
        const bool powered = !blocked && (r > deadPwm || r < -deadPwm);
        if (powered) {
            vel += (0.17f * r - vel) * dt / 0.1f;
        } else {
            const float dv = 60.0f * dt;
            vel = (vel > dv) ? vel - dv : (vel < -dv ? vel + dv : 0.0f);
        }
        if (blocked) vel = 0.0f;
        pos += vel * dt;
    }
};

// Runs the aligner every 10 ms until it is no longer active (or maxMs); returns the time used.
static uint32_t run(Aligner& a, SimRobot& r, uint32_t t0, uint32_t maxMs = 20000) {
    uint32_t t = t0;
    int16_t req = 0;
    while (a.active() && t - t0 < maxMs) {
        r.step(req, 0.010f);
        t += 10;
        req = a.update(r.pos, t);
    }
    for (int i = 0; i < 100; ++i) r.step(0, 0.010f);   // let it roll to a stop after the end
    return t - t0;
}

// The usual case: the robot was cut at line-following speed and rolls on PAST the target (the
// gripper ends up past the cube): it backs up to within 0.5 cm.
void test_rolls_past_then_backs_up() {
    SimRobot r;
    r.vel = 21.0f;
    Aligner a;
    a.start(1.0f, 0.0f, 0);                   // target 1 cm ahead, but it rolls ~3.7 cm
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_TRUE(a.why() == Why::Lined);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1.0f, r.pos);
    TEST_ASSERT_TRUE(a.moves() >= 1);
}

// The cube's middle was far behind the ultrasonic: the target is still ahead after rolling.
void test_target_ahead_goes_forward() {
    SimRobot r;
    r.vel = 21.0f;
    Aligner a;
    a.start(7.0f, 0.0f, 0);
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 7.0f, r.pos);
}

// Already level once it has stopped rolling: no move at all.
void test_already_there_after_rolling() {
    SimRobot r;
    r.vel = 21.0f;                            // rolls ~3.7 cm
    Aligner a;
    a.start(3.6f, 0.0f, 0);
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_EQUAL_UINT8(0, a.moves());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 3.6f, r.pos);
}

// After a move the coast is learned from how far the robot really rolled after the cut.
void test_coast_is_learned() {
    SimRobot r;
    Aligner a;
    a.start(-6.0f, 0.0f, 0);                  // standing still, target 6 cm behind
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, -6.0f, r.pos);
    TEST_ASSERT_TRUE(a.coast() > 0.0f);
    TEST_ASSERT_TRUE(a.coast() < 2.0f);
}

// Motors that don't turn below PWM 100: the PWM is raised until the robot moves. (Every PWM it
// starts with is below 100, so getting there at all proves the boost; the slow end may then fall
// below 100 again while the robot still rolls, so the last PWM is not checked.)
void test_low_pwm_is_boosted() {
    SimRobot r;
    r.deadPwm = 100.0f;
    Aligner a;
    a.start(4.0f, 0.0f, 0);
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 4.0f, r.pos);
    TEST_ASSERT_TRUE(a.moves() >= 1);
}

// Wheels blocked: it gives up after the time limit, with the power off.
void test_blocked_robot_times_out() {
    SimRobot r;
    r.blocked = true;
    Aligner a;
    a.start(3.0f, 0.0f, 0);
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Failed);
    TEST_ASSERT_TRUE(a.why() == Why::Timeout);
    TEST_ASSERT_EQUAL_INT16(0, a.update(r.pos, 999999));
    TEST_ASSERT_EQUAL_INT16(170, a.pwm());    // raised all the way first
}

// A target more than maxCm away is a mistake: it does not move.
void test_target_too_far_is_refused() {
    Aligner a;
    a.start(20.0f, 0.0f, 0);
    TEST_ASSERT_TRUE(a.state() == State::Failed);
    TEST_ASSERT_TRUE(a.why() == Why::TooFar);
    TEST_ASSERT_EQUAL_INT16(0, a.update(0.0f, 10));
}

// It waits for the robot to stop rolling before it judges where it is.
void test_waits_until_stopped() {
    Aligner a;
    a.start(0.0f, 0.0f, 0);
    // Still rolling 0.5 cm every 10 ms: no decision yet.
    float pos = 0.0f;
    for (uint32_t t = 10; t <= 500; t += 10) {
        pos += 0.5f;
        TEST_ASSERT_EQUAL_INT16(0, a.update(pos, t));
        TEST_ASSERT_TRUE(a.state() == State::Settle);
    }
    // Then it stands still 150 ms: 25 cm past the target, too far to have been a real... it moves back.
    for (uint32_t t = 510; t <= 670; t += 10) a.update(pos, t);
    TEST_ASSERT_TRUE(a.state() == State::Move);
    TEST_ASSERT_TRUE(a.update(pos, 680) < 0);  // backwards
}

// Gives up after maxMoves moves when it never gets close (a robot that always overshoots a lot).
void test_too_many_moves() {
    Params p;
    p.maxMoves = 2;
    Aligner a(p);
    a.start(2.0f, 0.0f, 0);
    float pos = 0.0f;
    uint32_t t = 0;
    // Each time it moves, jump 4 cm past the target in its direction, then stand still.
    while (a.active() && t < 20000) {
        t += 10;
        const int16_t req = a.update(pos, t);
        if (req > 0) pos = a.target() + 4.0f;
        if (req < 0) pos = a.target() - 4.0f;
    }
    TEST_ASSERT_TRUE(a.state() == State::Failed);
    TEST_ASSERT_TRUE(a.why() == Why::TooManyMoves);
    TEST_ASSERT_EQUAL_UINT8(2, a.moves());
}

// Used in degrees to straighten the robot (hw_robot): finer settings, the same logic. Pointing
// 6 deg right of the line (heading -6), turn back to within 1 deg.
void test_straighten_in_degrees() {
    Params p;
    p.toleranceCm = 1.0f;
    p.movePwm     = 80;
    p.slowPwm     = 70;
    p.slowZoneCm  = 4.0f;
    p.coastCm     = 1.0f;
    p.minMoveCm   = 0.3f;
    p.stillCm     = 0.2f;
    p.maxCm       = 20.0f;
    SimRobot r;                               // here pos = heading, deg
    r.pos = -6.0f;
    Aligner a(p);
    a.start(0.0f, r.pos, 0);
    run(a, r, 0);
    TEST_ASSERT_TRUE(a.state() == State::Done);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.pos);
    TEST_ASSERT_TRUE(a.moves() >= 1);
    // 25 deg off: the line's direction must be wrong, it does not turn
    Aligner b(p);
    b.start(0.0f, -25.0f, 0);
    TEST_ASSERT_TRUE(b.why() == Why::TooFar);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_straighten_in_degrees);
    RUN_TEST(test_rolls_past_then_backs_up);
    RUN_TEST(test_target_ahead_goes_forward);
    RUN_TEST(test_already_there_after_rolling);
    RUN_TEST(test_coast_is_learned);
    RUN_TEST(test_low_pwm_is_boosted);
    RUN_TEST(test_blocked_robot_times_out);
    RUN_TEST(test_target_too_far_is_refused);
    RUN_TEST(test_waits_until_stopped);
    RUN_TEST(test_too_many_moves);
    return UNITY_END();
}
