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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_cubes_close_up);
    RUN_TEST(test_far_cubes_are_none);
    RUN_TEST(test_two_cm);
    RUN_TEST(test_dark_is_none);
    RUN_TEST(test_result_details);
    RUN_TEST(test_led_method_cards_at_4cm);
    RUN_TEST(test_led_method_blue_cube);
    RUN_TEST(test_led_method_nothing_in_front);
    return UNITY_END();
}
