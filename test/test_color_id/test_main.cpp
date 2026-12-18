// Cube colour tests (src/core/color_id.h) - run on the PC with:  pio test -e test
// The readings are the raw means of the 30 Nov 2026 desk test (tests/results/2026-11-30_color_distance.csv):
// BH1745, LEDs on, gain x1, cube face d cm from the sensor, room light on.
#include <unity.h>
#include "core/color_id.h"

using namespace colorid;

void setUp() {}
void tearDown() {}

static Colour see(uint16_t R, uint16_t G, uint16_t B, uint16_t C) {
    Params p;
    return classify(p, R, G, B, C).colour;
}

// Close up (0.5-1.5 cm): each cube is its own colour.
void test_cubes_close_up() {
    TEST_ASSERT_TRUE(see(3426, 4934, 585, 505) == Colour::Yellow);   // 0.5 cm
    TEST_ASSERT_TRUE(see(335, 864, 982, 99) == Colour::Blue);
    TEST_ASSERT_TRUE(see(2188, 605, 276, 185) == Colour::Red);
    TEST_ASSERT_TRUE(see(2880, 3998, 497, 406) == Colour::Yellow);   // 1 cm
    TEST_ASSERT_TRUE(see(279, 865, 1065, 97) == Colour::Blue);
    TEST_ASSERT_TRUE(see(2313, 508, 255, 178) == Colour::Red);
    TEST_ASSERT_TRUE(see(1770, 2448, 350, 252) == Colour::Yellow);   // 1.5 cm
    TEST_ASSERT_TRUE(see(236, 614, 576, 70) == Colour::Blue);
    TEST_ASSERT_TRUE(see(1267, 488, 222, 115) == Colour::Red);
}

// From 3 cm on the room light wins: nothing counts as a cube (the arm keeps going).
void test_far_cubes_are_none() {
    TEST_ASSERT_TRUE(see(459, 689, 197, 77) == Colour::None);   // yellow, 3 cm
    TEST_ASSERT_TRUE(see(228, 430, 236, 50) == Colour::None);   // blue, 3 cm
    TEST_ASSERT_TRUE(see(427, 460, 195, 64) == Colour::None);   // red, 3 cm
    TEST_ASSERT_TRUE(see(430, 651, 228, 76) == Colour::None);   // yellow, 4 cm
    TEST_ASSERT_TRUE(see(377, 608, 235, 71) == Colour::None);   // yellow, 5 cm
    TEST_ASSERT_TRUE(see(443, 606, 224, 75) == Colour::None);   // nothing in front
}

// At 2 cm: yellow already shows, blue and red not yet (they are seen from ~1.5 cm).
void test_two_cm() {
    TEST_ASSERT_TRUE(see(996, 1387, 257, 147) == Colour::Yellow);
    TEST_ASSERT_TRUE(see(211, 448, 315, 52) == Colour::None);
    TEST_ASSERT_TRUE(see(634, 432, 187, 72) == Colour::None);
}

// No light at all (sensor covered, LEDs off): none, and no division by zero.
void test_dark_is_none() {
    TEST_ASSERT_TRUE(see(0, 0, 0, 0) == Colour::None);
    TEST_ASSERT_TRUE(see(5, 9, 3, 2) == Colour::None);
}

// The fingerprint and the distance to the chosen reference come back with the colour.
void test_result_details() {
    Params p;
    const Result r = classify(p, 279, 865, 1065, 97);   // blue, 1 cm
    TEST_ASSERT_TRUE(r.colour == Colour::Blue);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.876f, r.r);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.979f, r.b);
    TEST_ASSERT_TRUE(r.dist < 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, sqrtApprox(4.0f));
}

// LED method: values are LEDs-on minus LEDs-off means at gain x16, cards 4 cm under the sensor,
// 30 Nov (tests/results/2026-11-30_color_card_roomlight.csv, run B: no shade).
static Colour led(float R, float G, float B, float C) {
    Params p;
    return classifyLed(p, R, G, B, C).colour;
}

void test_led_method_cards_at_4cm() {
    TEST_ASSERT_TRUE(led(3882.0f, 5620.1f, 684.3f, 553.8f) == Colour::Yellow);   // yellow card
    TEST_ASSERT_TRUE(led(2972.2f, 536.6f, 350.9f, 210.3f) == Colour::Red);       // red card
    TEST_ASSERT_TRUE(led(3171.0f, 625.1f, 387.6f, 224.5f) == Colour::Red);       // red card, paper shade
    TEST_ASSERT_TRUE(led(324.5f, 552.8f, 340.3f, 65.0f) == Colour::None);        // black card: no cube colour
    TEST_ASSERT_TRUE(led(415.7f, 1365.6f, 509.0f, 111.8f) == Colour::None);      // green card: no cube colour
}

// Blue: no blue card that day. The blue cube's 1 cm fingerprint (mostly its own LED light) must come
// out blue whatever the brightness: on minus off removes the room light, only the scale changes.
void test_led_method_blue_cube() {
    TEST_ASSERT_TRUE(led(279.0f, 865.0f, 1065.0f, 97.0f) == Colour::Blue);
    TEST_ASSERT_TRUE(led(279.0f * 16, 865.0f * 16, 1065.0f * 16, 97.0f * 16) == Colour::Blue);
}

// Nothing in front: almost no LED light comes back, whatever its fingerprint.
void test_led_method_nothing_in_front() {
    TEST_ASSERT_TRUE(led(279.0f / 4, 865.0f / 4, 1065.0f / 4, 30.0f) == Colour::None);   // below minLedC
    TEST_ASSERT_TRUE(led(0.0f, 0.0f, 0.0f, 0.0f) == Colour::None);
    TEST_ASSERT_TRUE(led(5.4f, 11.0f, 9.4f, 1.2f) == Colour::None);                       // black at x1
}

// Background mix: D and the background are R, G, B, C (LEDs on minus off, x16) from the robot,
// 10 Dec evening (logs/device-monitor-261210-165556.log; D = the printed value + the baseline that
// was taken off it). The pick took the background from the first readings of each reach.
static MixResult mix(float R, float G, float B, float C, float bR, float bG, float bB, float bC) {
    Params p;
    const float D[4]  = {R, G, B, C};
    const float bg[4] = {bR, bG, bB, bC};
    return classifyMix(p, D, bg);
}

// Blue: the cube hides part of the background, so subtracting it gave R and G below zero.
void test_mix_blue_cube_hides_the_background() {
    TEST_ASSERT_TRUE(mix(2299, 4979, 5592, 489, 1609, 4862, 3597, 259).colour == Colour::Blue);
    TEST_ASSERT_TRUE(mix(2355, 5107, 5375, 439, 1609, 4862, 3597, 259).colour == Colour::Blue);
    TEST_ASSERT_TRUE(mix(3869, 5587, 4953, 433, 3869, 5587, 3748, 203).colour == Colour::Blue);
    const MixResult r = mix(2299, 4979, 5592, 489, 1609, 4862, 3597, 259);
    TEST_ASSERT_TRUE(r.share < 0.7f);      // much of the background hidden
    TEST_ASSERT_TRUE(r.cubeC > 200.0f);
}

void test_mix_yellow_and_red() {
    TEST_ASSERT_TRUE(mix(6504, 10182, 3498, 819, 4601, 7277, 3498, 541).colour == Colour::Yellow);
    TEST_ASSERT_TRUE(mix(8371, 12013, 3498, 1030, 4601, 7277, 3498, 541).colour == Colour::Yellow);
    TEST_ASSERT_TRUE(mix(9625, 3630, 2163, 732, 2070, 2779, 1790, 255).colour == Colour::Red);
    TEST_ASSERT_TRUE(mix(8453, 3780, 2483, 680, 2070, 2779, 1790, 255).colour == Colour::Red);
    TEST_ASSERT_TRUE(mix(5143, 3962, 2526, 493, 2070, 2779, 1790, 255).colour == Colour::Red);   // cube + background
}

void test_mix_background_alone_is_none() {
    const MixResult r = mix(3536, 5742, 3783, 471, 3536, 5742, 3783, 471);
    TEST_ASSERT_TRUE(r.colour == Colour::None);
    TEST_ASSERT_TRUE(r.cubeC < 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, r.share);
}

void test_mix_unclear_is_none() {
    // yellow and blue fit about as well (the cube's edge, far): none
    TEST_ASSERT_TRUE(mix(3869, 5587, 3748, 563, 3869, 5587, 3748, 203).colour == Colour::None);
    TEST_ASSERT_TRUE(mix(2957, 5415, 4659, 552, 1609, 4862, 3597, 259).colour == Colour::None);
    // a little more red than the background, but too little light for a cube
    TEST_ASSERT_TRUE(mix(2889, 4931, 3911, 463, 1609, 4862, 3597, 259).colour == Colour::None);
}

// No background (all 0): a plain fingerprint fit (the 30 Nov cards at 4 cm, x16).
void test_mix_without_background() {
    TEST_ASSERT_TRUE(mix(3882.0f, 5620.1f, 684.3f, 553.8f, 0, 0, 0, 0).colour == Colour::Yellow);
    TEST_ASSERT_TRUE(mix(2972.2f, 536.6f, 350.9f, 210.3f, 0, 0, 0, 0).colour == Colour::Red);
    TEST_ASSERT_TRUE(mix(279.0f * 16, 865.0f * 16, 1065.0f * 16, 97.0f * 16, 0, 0, 0, 0).colour == Colour::Blue);
    TEST_ASSERT_TRUE(mix(324.5f, 552.8f, 340.3f, 65.0f, 0, 0, 0, 0).colour == Colour::None);   // black card
    TEST_ASSERT_TRUE(mix(0, 0, 0, 0, 0, 0, 0, 0).colour == Colour::None);
}

// The backgrounds of 18 Dec (logs/device-monitor-261218-020509.log): 4 on the plain mat, 2 bright (a deposit's edge line, most
// likely), 2 over a blue cube. Only the mat ones may be kept.
void test_background_must_be_the_mat() {
    const float mat[4] = {4643, 7970, 5244, 846};
    const float good[4][4] = {{4686, 7995, 5275, 850}, {4973, 8416, 5094, 892}, {4676, 8002, 5288, 843}, {4237, 7468, 5318, 801}};
    const float bad[4][4]  = {{15723, 23989, 5023, 2276}, {32167, 46212, 6951, 4388}, {3784, 7187, 6235, 769}, {3841, 10574, 13636, 1064}};
    for (int i = 0; i < 4; ++i) TEST_ASSERT_TRUE(looksLikeMat(good[i], mat, 0.15f, 0.6f, 1.6f));
    for (int i = 0; i < 4; ++i) TEST_ASSERT_FALSE(looksLikeMat(bad[i], mat, 0.15f, 0.6f, 1.6f));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_cubes_close_up);
    RUN_TEST(test_far_cubes_are_none);
    RUN_TEST(test_two_cm);
    RUN_TEST(test_dark_is_none);
    RUN_TEST(test_result_details);
    RUN_TEST(test_led_method_cards_at_4cm);
    RUN_TEST(test_mix_blue_cube_hides_the_background);
    RUN_TEST(test_mix_yellow_and_red);
    RUN_TEST(test_mix_background_alone_is_none);
    RUN_TEST(test_mix_unclear_is_none);
    RUN_TEST(test_mix_without_background);
    RUN_TEST(test_led_method_blue_cube);
    RUN_TEST(test_led_method_nothing_in_front);
    RUN_TEST(test_background_must_be_the_mat);
    return UNITY_END();
}
