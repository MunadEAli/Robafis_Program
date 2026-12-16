// Auto-test sequence tests (src/core/autotest.h) - run on the PC with:  pio test -e test
#include <unity.h>
#include "core/autotest.h"

using namespace autotest;

void setUp() {}
void tearDown() {}

// Drives the whole sequence with a cube at x = cube; returns the jaws' x when the cube is let go.
static float run(AutoTest& a, float cube) {
    float d = 100.0f;                 // whatever the encoders say at the start
    a.start(d);
    d += 27.6f;                       // to the line, turn
    a.joined(d);
    TEST_ASSERT_TRUE(a.step() == Step::Seek);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 31.25f, a.x(d));
    const float behind = 5.0f;        // the cube is known once the ultrasonic is 5 cm past its middle
    d += cube + behind - cfg::US_AHEAD_OF_AXLE_CM - 31.25f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cube, a.cubeX(d, behind));
    TEST_ASSERT_TRUE(AutoTest::inPickupArea(a.cubeX(d, behind)));
    TEST_ASSERT_FALSE(a.tooFar(d));
    a.cubeFound();
    d += behind < cfg::GRIP_BEHIND_US_CM ? cfg::GRIP_BEHIND_US_CM - behind : 0.0f;   // line-up
    a.pickEnded(true, d);
    TEST_ASSERT_TRUE(a.step() == Step::Turn);
    const float axle = a.x(d);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cube - cfg::GRIP_AHEAD_OF_AXLE_CM, axle);
    d += 1.7f;                        // the wheels do not turn exactly alike while spinning
    TEST_ASSERT_FLOAT_WITHIN(0.01f, axle, a.x(d));
    a.turned(d);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, axle, a.x(d));
    while (!a.nearZone(d)) d += 0.1f;
    a.zoneMove();
    d += a.toZone(d);                 // forward or backward
    a.place();
    const float jaws = a.x(d) - cfg::GRIP_AHEAD_OF_AXLE_CM;   // facing -x
    a.placed();
    TEST_ASSERT_TRUE(a.step() == Step::Done);
    TEST_ASSERT_FALSE(a.active());
    return jaws;
}

void test_whole_sequence() {
    AutoTest a;
    const float cubes[] = {56.5f, 60.0f, 65.0f, 73.5f, 100.0f};   // 56.5: has to back up to Habitat
    for (uint8_t i = 0; i < 5; ++i) TEST_ASSERT_FLOAT_WITHIN(0.1f, cfg::ZONE_X[1], run(a, cubes[i]));
}

void test_echo_between_pickup_areas_is_no_cube() {
    TEST_ASSERT_FALSE(AutoTest::inPickupArea(47.5f));
    TEST_ASSERT_FALSE(AutoTest::inPickupArea(82.5f));
    TEST_ASSERT_FALSE(AutoTest::inPickupArea(120.0f));
    TEST_ASSERT_TRUE(AutoTest::inPickupArea(53.0f));
}

void test_no_cube_ends_before_the_boundary() {
    AutoTest a;
    a.start(0);
    a.joined(0);
    float d = 0;
    while (!a.tooFar(d)) d += 0.1f;
    TEST_ASSERT_TRUE(a.x(d) + 19.0f < cfg::TRACK_W_CM);   // the front stays on the mat
    // ...but far enough that a cube at the end of the last pick-up area has been passed
    TEST_ASSERT_TRUE(a.x(d) + cfg::US_AHEAD_OF_AXLE_CM > cfg::DEPOSIT_X_MAX[2] + 4.0f);
}

void test_failed_pick_seeks_on_then_gives_up() {
    AutoTest a;
    a.start(0);
    a.joined(0);
    for (uint8_t i = 1; i < cfg::AUTOTEST_PICK_TRIES; ++i) {
        a.cubeFound();
        a.pickEnded(false, 30);
        TEST_ASSERT_TRUE(a.step() == Step::Seek);
    }
    a.cubeFound();
    a.pickEnded(false, 60);
    TEST_ASSERT_TRUE(a.step() == Step::Failed);
}

void test_steps_only_in_order_and_stop() {
    AutoTest a;
    a.placed();
    a.turned(0);
    a.fail();
    TEST_ASSERT_TRUE(a.step() == Step::Idle);
    a.start(0);
    a.place();
    TEST_ASSERT_TRUE(a.step() == Step::Join);
    a.fail();
    TEST_ASSERT_TRUE(a.step() == Step::Failed);
    a.joined(0);
    TEST_ASSERT_TRUE(a.step() == Step::Failed);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_whole_sequence);
    RUN_TEST(test_echo_between_pickup_areas_is_no_cube);
    RUN_TEST(test_no_cube_ends_before_the_boundary);
    RUN_TEST(test_failed_pick_seeks_on_then_gives_up);
    RUN_TEST(test_steps_only_in_order_and_stop);
    return UNITY_END();
}
