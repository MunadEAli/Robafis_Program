// Cube scan tests (src/core/scan.h) - run on the PC with:  pio test -e test
// Readings are fed 1.1 cm apart: hw_robot reads every 50 ms at about 21 cm/s (PWM 140).
// The tests marked "9 Dec" feed the readings the robot really made that day (logs, hw_robot g).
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

// A robot-sized echo is a ROBOT even far away (it must never be taken for a cube or ignored).
void test_wide_echo_far_away_is_still_a_robot() {
    Feed f;
    float wide[22];
    for (float& v : wide) v = 21.0f;
    f.run(wide, 22);
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Robot);
}

// Between cube and robot: OBSTACLE (don't grab).
void test_middle_width_is_an_obstacle() {
    Feed f;
    float mid[13];
    for (float& v : mid) v = 10.0f;
    f.run(mid, 13);                                    // 13.2 cm seen
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
}

// 9 Dec: a cube at 11.5 cm, 9 readings, 8.6 cm wide on the robot (8.8 here): CUBE.
void test_9dec_cube_is_a_cube() {
    Feed f;
    const float cube[] = {13.4f, 13.5f, 13.5f, 13.5f, 11.8f, 11.5f, 11.1f, 14.1f, 13.3f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 12));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.5f, f.last.dist);
}

// 9 Dec: the box ~20 cm away, 13.9 cm wide on the robot (14.3 here). The first rule (width minus
// the beam's widening, 2 x 19.7 x 0.25) called it a 4 cm cube and stopped. Its flat face reads
// 19.6-21.5 cm all along, so its core is its full width; a cube's core there is at most 11.8 cm.
void test_9dec_box_far_away_is_not_a_cube() {
    Feed f;
    const float box[] = {21.3f, 19.7f, 19.6f, 19.9f, 20.0f, 20.9f, 21.2f, 21.5f, 0,
                         21.0f, 20.4f, 20.1f, 20.2f, 21.1f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(box, 17));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 19.7f, f.last.dist);
}

// 9 Dec: a cube deep in the deposit at ~19 cm, 10.8 cm wide (11.0 here), core 9.9: CUBE.
void test_9dec_cube_at_19cm_is_a_cube() {
    Feed f;
    const float obj[] = {20.9f, 19.4f, 0, 19.6f, 18.8f, 18.8f, 19.0f, 19.5f, 20.7f, 21.6f, 22.9f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(obj, 14));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 18.8f, f.last.dist);
}

// The widest a cube's core may look: 11.0 cm at 12 cm, 11.8 cm at 20 cm.
void test_cube_limit_grows_with_distance() {
    const Params p;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.0f, cubeMaxAt(p, 12.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 11.8f, cubeMaxAt(p, 20.0f));
    // An 11.0 cm echo: too wide for a cube at 8 cm (10.6), fine at 20 cm.
    float at8[11], at20[11];
    for (float& v : at8) v = 8.0f;
    for (float& v : at20) v = 20.0f;
    Feed a;
    a.run(at8, 11);
    a.misses(3);
    TEST_ASSERT_TRUE(a.last.kind == Kind::Obstacle);
    Feed b;
    b.run(at20, 11);
    b.misses(3);
    TEST_ASSERT_TRUE(b.last.kind == Kind::Cube);
}

// 9 Dec, MISSED with the full width: a cube at 18.3 cm at the far edge of the deposit. Its edge
// readings came back 2-4 cm long (22.5, 21.8, 21.3), so it looked 12.7 cm wide (13.2 here). Its
// core (readings up to 21.3 cm) is 11.0 cm here (10.6 on the robot): CUBE.
void test_9dec_far_cube_with_long_edges_is_a_cube() {
    Feed f;
    const float cube[] = {22.5f, 0, 20.6f, 19.9f, 19.4f, 19.6f, 18.3f, 18.2f, 18.8f, 18.8f,
                          20.6f, 21.8f, 21.3f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 16));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12 * STEP, f.last.width);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 18.3f, f.last.dist);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2 * STEP, f.last.coreFirst);    // 22.5 left out
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12 * STEP, f.last.coreLast);    // 21.3 kept (= 18.3 + 3)
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
}

// 9 Dec, MISSED with the full width: a cube at 8 cm with something at 21 cm behind it, before and
// after. One object 14.3 cm wide; its core (the readings near 8 cm) is 7.7 cm: CUBE.
void test_9dec_near_cube_in_front_of_far_echoes_is_a_cube() {
    Feed f;
    const float obj[] = {21.4f, 21.1f, 20.9f, 21.1f, 10.7f, 9.5f, 8.1f, 8.4f, 8.1f, 8.7f, 9.4f, 10.4f,
                         21.0f, 21.9f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(obj, 17));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 13 * STEP, f.last.width);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7 * STEP, f.last.core);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.5f * STEP, f.last.centre());   // middle of the near part
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
}

// 9 Dec, MISSED with the normal start: a tilted cube at ~22 cm answered only now and then. Three
// readings within 8, all within 3 cm: a FAINT object, 8.8 cm wide here: CUBE.
void test_9dec_faint_tilted_cube_is_found() {
    Feed f;
    const float cube[] = {23.4f, 0, 0, 22.9f, 0, 0, 0, 21.8f, 21.3f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 12));
    TEST_ASSERT_TRUE(f.last.faint);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, f.last.xFirst);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8 * STEP, f.last.width);
    TEST_ASSERT_EQUAL_UINT8(4, f.last.readings);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
}

// Faint echoes too far apart (3 within 9 readings) are not an object.
void test_faint_echoes_too_far_apart_are_nothing() {
    Feed f;
    const float stray[] = {20.0f, 0, 0, 0, 20.5f, 0, 0, 0, 21.0f, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(0, f.run(stray, 13));
    TEST_ASSERT_FALSE(f.s.seeing());
}

// Faint echoes at different distances (stray echoes, not one object) are not an object.
void test_faint_echoes_at_different_distances_are_nothing() {
    Feed f;
    const float stray[] = {10.0f, 0, 0, 18.0f, 0, 0, 14.0f, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(0, f.run(stray, 11));
    TEST_ASSERT_FALSE(f.s.seeing());
}

// A normal object is not marked faint.
void test_normal_start_is_not_faint() {
    Feed f;
    const float cube[] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 0, 0, 0};
    f.run(cube, 8);
    TEST_ASSERT_FALSE(f.last.faint);
}

// 9 Dec: something 12-15 cm away, 14 readings in a row, 13.8 cm wide: not a cube.
void test_9dec_wide_object_near_is_an_obstacle() {
    Feed f;
    const float obj[] = {14.4f, 13.8f, 14.9f, 12.8f, 14.5f, 13.0f, 13.5f, 12.1f, 13.5f, 12.5f,
                         13.7f, 12.2f, 14.1f, 14.4f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(obj, 17));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
}

// The same cube-sized echo is a CUBE up to cubeMaxDistCm (22 cm) and FAR beyond.
void test_cube_sized_echo_counts_only_when_near() {
    Feed a;
    float near[8];
    for (float& v : near) v = 22.0f;
    a.run(near, 8);
    a.misses(3);
    TEST_ASSERT_TRUE(a.last.kind == Kind::Cube);

    Feed b;
    float far[8];
    for (float& v : far) v = 23.0f;
    b.run(far, 8);
    b.misses(3);
    TEST_ASSERT_TRUE(b.last.kind == Kind::Far);
}

// The same 12.1 cm echo close by is not a cube either: too wide.
void test_too_wide_close_by_is_not_a_cube() {
    Feed f;
    float near[12];
    for (float& v : near) v = 5.0f;
    f.run(near, 12);                                   // 12.1 cm seen
    f.misses(3);
    TEST_ASSERT_TRUE(f.last.kind == Kind::Obstacle);
}

// 9 Dec: the cube's echo came back only every other reading. One miss is allowed between the
// first two readings, so the object starts at the very first one (60.2 cm on the robot).
void test_9dec_one_gap_allowed_at_the_start() {
    Feed f;
    const float cube[] = {12.6f, 0, 11.9f, 15.3f, 0, 11.5f, 12.7f, 0, 13.5f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 12));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, f.last.xFirst);       // the 12.6 reading
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8 * STEP, f.last.width);
    TEST_ASSERT_EQUAL_UINT8(6, f.last.readings);
}

// Two misses in a row before the second reading: no object (two stray echoes far apart).
void test_two_gaps_at_the_start_cancel_it() {
    Feed f;
    const float stray[] = {14.0f, 0, 0, 14.0f, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(0, f.run(stray, 8));
    TEST_ASSERT_FALSE(f.s.seeing());
}

// Two stray echoes with one miss between do start an object, but it is far too short: NOISE.
void test_two_strays_one_gap_apart_are_noise() {
    Feed f;
    const float stray[] = {14.0f, 0, 14.0f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(stray, 6));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Noise);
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

// Auto-test runs of 15 Dec (log 261215-174455): the cube was there and gave 3-4 good echoes, but looked only
// 2.5-4.0 cm wide and was ignored.
void test_cube_with_few_echoes_is_a_cube() {
    const float runs[3][6] = {{13.5f, 12.7f, 13.9f, 15.5f, 0, 0}, {14.0f, 13.2f, 12.3f, 14.6f, 0, 0}, {14.8f, 13.1f, 13.1f, 0, 0, 0}};
    for (uint8_t r = 0; r < 3; ++r) {
        Scanner s;
        bool ended = false;
        for (uint8_t i = 0; i < 8 && !ended; ++i) ended = s.update(17.4f + 1.25f * i, i < 6 ? runs[r][i] : 0.0f);
        TEST_ASSERT_TRUE(ended);
        TEST_ASSERT_TRUE(s.object().width < 4.0f);
        TEST_ASSERT_TRUE(s.object().kind == Kind::Cube);
    }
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
                         13.0f, 13.0f, 13.0f, 13.0f, 13.0f, 13.0f, 13.0f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(2, f.run(two, 20));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 13.0f, f.last.dist);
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

// A grazing edge reading > centerBandCm (2 cm) beyond dist does not pull centre() off the cube.
void test_centre_ignores_asymmetric_grazing_edge() {
    Feed f;
    // Closest face is at indices 2..4 (14.0 cm); index 0 is a +2.5 cm grazing echo on the leading side only.
    const float cube[] = {16.5f, 15.2f, 14.0f, 13.9f, 14.1f, 15.1f, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(1, f.run(cube, 9));
    TEST_ASSERT_TRUE(f.last.kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.0f, f.last.dist);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5 * STEP, f.last.core);          // 16.5 is within coreBandCm (3 cm)
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.0f * STEP, f.last.centre());   // 16.5 excluded from 2 cm centre band: (1+5)/2 = 3.0
}

// Heading logged at the moment the ultrasonic passed the cube's centre.
void test_center_heading_interpolated_at_cube_center() {
    Scanner s;
    const float cm[]  = {15.0f, 14.0f, 14.0f, 14.0f, 15.0f, 0, 0, 0};
    const float hdg[] = { 1.0f,  2.0f,  3.5f,  4.0f,  5.0f, 6.0f, 7.0f, 8.0f};
    bool ended = false;
    for (int i = 0; i < 8; ++i) {
        if (s.update(i * STEP, cm[i], hdg[i])) ended = true;
    }
    TEST_ASSERT_TRUE(ended);
    TEST_ASSERT_TRUE(s.object().kind == Kind::Cube);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * STEP, s.object().centre());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.5f, s.object().centerHeading);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_cube_at_10cm_is_a_cube);
    RUN_TEST(test_wide_echo_is_a_robot);
    RUN_TEST(test_wide_echo_far_away_is_still_a_robot);
    RUN_TEST(test_middle_width_is_an_obstacle);
    RUN_TEST(test_9dec_cube_is_a_cube);
    RUN_TEST(test_9dec_box_far_away_is_not_a_cube);
    RUN_TEST(test_9dec_cube_at_19cm_is_a_cube);
    RUN_TEST(test_cube_limit_grows_with_distance);
    RUN_TEST(test_9dec_far_cube_with_long_edges_is_a_cube);
    RUN_TEST(test_9dec_near_cube_in_front_of_far_echoes_is_a_cube);
    RUN_TEST(test_9dec_faint_tilted_cube_is_found);
    RUN_TEST(test_faint_echoes_too_far_apart_are_nothing);
    RUN_TEST(test_faint_echoes_at_different_distances_are_nothing);
    RUN_TEST(test_normal_start_is_not_faint);
    RUN_TEST(test_9dec_wide_object_near_is_an_obstacle);
    RUN_TEST(test_cube_sized_echo_counts_only_when_near);
    RUN_TEST(test_too_wide_close_by_is_not_a_cube);
    RUN_TEST(test_9dec_one_gap_allowed_at_the_start);
    RUN_TEST(test_two_gaps_at_the_start_cancel_it);
    RUN_TEST(test_two_strays_one_gap_apart_are_noise);
    RUN_TEST(test_single_stray_echo_is_not_an_object);
    RUN_TEST(test_short_burst_is_noise);
    RUN_TEST(test_cube_with_few_echoes_is_a_cube);
    RUN_TEST(test_readings_out_of_range_do_not_count);
    RUN_TEST(test_dropouts_inside_do_not_split_it);
    RUN_TEST(test_ends_only_after_three_misses);
    RUN_TEST(test_two_cubes_in_a_row);
    RUN_TEST(test_distance_skips_one_short_outlier);
    RUN_TEST(test_flush_reports_the_object_in_view);
    RUN_TEST(test_reset_forgets_an_object_in_view);
    RUN_TEST(test_centre_ignores_asymmetric_grazing_edge);
    RUN_TEST(test_center_heading_interpolated_at_cube_center);
    return UNITY_END();
}
