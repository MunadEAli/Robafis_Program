// Cube scan tests (src/core/scan.h) - run on the PC with:  pio test -e test
// Readings are fed 1.1 cm apart: hw_robot reads every 50 ms at about 22 cm/s (PWM 140).
#include <unity.h>
#include "core/scan.h"

using namespace scan;

void setUp() {}
void tearDown() {}

static const float STEP = 1.1f;

struct Feed {
    Scanner s;
    float   x = 0.0f;
    int     ended = 0;   // objects that ended
    Object  last{};
    explicit Feed(const Params& p = Params()) : s(p) {}
    // Feeds the readings in order, STEP apart; returns how many objects ended meanwhile.
    int run(const float* cm, int n) {
        int got = 0;
        for (int i = 0; i < n; ++i) {
            if (s.update(x, cm[i])) {
                last = s.object();
                ++got;
                ++ended;
            }
            x += STEP;
        }
        return got;
    }
    int misses(int n) {
        static const float none[16] = {0};
        return run(none, n);
    }
};

// Desk test 4 style: a cube at 10 cm, edges reading long, 7 readings = 6.6 cm apparent.
void test_cube_at_10cm_is_a_cube() {
    Feed f;
    f.misses(5);
    const float cube[] = {12.0f, 11.0f, 10.2f, 10.0f, 10.1f, 10.4f, 11.8f};
    TEST_ASSERT_EQUAL_INT(0, f.run(cube, 7));
    TEST_ASSERT_TRUE(f.s.seeing());
    TEST_ASSERT_EQUAL_INT(1, f.misses(3));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.6f, f.last.width);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.1f, f.last.dist);             // second closest
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.6f - 2 * 10.1f * 0.25f, f.last.trueWidth);
    TEST_ASSERT_EQUAL_UINT8(7, f.last.readings);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5 * STEP + 3 * STEP, f.last.centre());   // first at 5, last at 11
}

// The 16 cm ruler looked 23 cm wide at 10 cm: ROBOT.
void test_wide_echo_is_a_robot() {
    Feed f;
    float wide[22];
    for (float& v : wide) v = 10.0f;
    f.run(wide, 22);                                   // 21 x 1.1 = 23.1 cm
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Robot);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 23.1f, f.last.width);
}

// Between cube and robot: OBSTACLE (don't grab).
void test_middle_width_is_an_obstacle() {
    Feed f;
    float mid[13];
    for (float& v : mid) v = 10.0f;
    f.run(mid, 13);                                    // 13.2 cm apparent, 8.2 estimated
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
}

// A cube deep in the deposit looks wider (the beam widens): still a cube. A fixed "12 cm" limit
// would have called this 12.1 cm echo an obstacle.
void test_far_cube_is_still_a_cube() {
    Feed f;
    float far[12];
    for (float& v : far) v = 20.0f;
    f.run(far, 12);                                    // 12.1 cm apparent at 20 cm -> 2.1 cm
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
}

// The same 12.1 cm echo close by (5 cm) is not a cube.
void test_same_width_close_by_is_not_a_cube() {
    Feed f;
    float near[12];
    for (float& v : near) v = 5.0f;
    f.run(near, 12);                                   // 12.1 - 2.5 = 9.6 cm
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
}

void test_single_stray_echo_is_not_an_object() {
    Feed f;
    const float stray[] = {0, 0, 15.0f, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(0, f.run(stray, 8));
    TEST_ASSERT_FALSE(f.s.seeing());
}

// Two readings start an object, but 2 readings = 1.1 cm: too small for a cube.
void test_short_burst_is_noise() {
    Feed f;
    const float burst[] = {14.0f, 14.2f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(burst, 5));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Noise);
}

void test_readings_out_of_range_do_not_count() {
    Feed f;
    const float out[] = {40.0f, 48.0f, 30.0f, 2.0f, 1.5f, 26.0f, 0, 60.0f};
    TEST_ASSERT_EQUAL_INT(0, f.run(out, 8));
    TEST_ASSERT_FALSE(f.s.seeing());
}

// One or two missed readings inside a cube do not split it.
void test_dropouts_inside_do_not_split_it() {
    Feed f;
    const float cube[] = {11.0f, 10.0f, 0, 10.0f, 0, 0, 10.2f, 11.5f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 11));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7 * STEP, f.last.width);
    TEST_ASSERT_EQUAL_UINT8(5, f.last.readings);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
}

// It ends at the 3rd miss, not before.
void test_ends_only_after_three_misses() {
    Feed f;
    const float cube[] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f};
    f.run(cube, 5);
    TEST_ASSERT_EQUAL_INT(0, f.misses(2));
    TEST_ASSERT_TRUE(f.s.seeing());
    TEST_ASSERT_EQUAL_INT(1, f.misses(1));
    TEST_ASSERT_FALSE(f.s.seeing());
}

void test_two_cubes_in_a_row() {
    Feed f;
    const float two[] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 0, 0, 0, 0,
                         15.0f, 15.0f, 15.0f, 15.0f, 15.0f, 15.0f, 15.0f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(2, f.run(two, 20));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.0f, f.last.dist);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10 * STEP, f.last.xFirst);
}

// The distance skips one short outlier at an edge (desk test: 7.3 cm for a cube at 14 cm).
void test_distance_skips_one_short_outlier() {
    Feed f;
    const float cube[] = {17.0f, 14.5f, 14.1f, 7.3f, 14.0f, 14.2f, 18.0f, 0, 0, 0};
    f.run(cube, 10);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.0f, f.last.dist);
}

// The robot stops while the object is still in view: flush() reports it.
void test_flush_reports_the_object_in_view() {
    Feed f;
    const float cube[] = {10.0f, 10.0f, 10.0f, 10.0f};
    f.run(cube, 4);
    TEST_ASSERT_TRUE(f.s.flush());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3 * STEP, f.s.object().width);
    TEST_ASSERT_FALSE(f.s.seeing());
    TEST_ASSERT_FALSE(f.s.flush());
}

void test_reset_forgets_an_object_in_view() {
    Feed f;
    const float cube[] = {10.0f, 10.0f, 10.0f};
    f.run(cube, 3);
    f.s.reset();
    TEST_ASSERT_FALSE(f.s.seeing());
    TEST_ASSERT_EQUAL_INT(0, f.misses(5));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_cube_at_10cm_is_a_cube);
    RUN_TEST(test_wide_echo_is_a_robot);
    RUN_TEST(test_middle_width_is_an_obstacle);
    RUN_TEST(test_far_cube_is_still_a_cube);
    RUN_TEST(test_same_width_close_by_is_not_a_cube);
    RUN_TEST(test_single_stray_echo_is_not_an_object);
    RUN_TEST(test_short_burst_is_noise);
    RUN_TEST(test_readings_out_of_range_do_not_count);
    RUN_TEST(test_dropouts_inside_do_not_split_it);
    RUN_TEST(test_ends_only_after_three_misses);
    RUN_TEST(test_two_cubes_in_a_row);
    RUN_TEST(test_distance_skips_one_short_outlier);
    RUN_TEST(test_flush_reports_the_object_in_view);
    RUN_TEST(test_reset_forgets_an_object_in_view);
    return UNITY_END();
}
