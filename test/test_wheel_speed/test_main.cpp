// Wheel speed control tests (src/core/wheel_speed.h) - run on the PC with:  pio test -e test
// A simulated motor (speed follows gain x PWM with a 80 ms lag) stands in for the real wheel.
#include <stdint.h>
#include <unity.h>
#include <math.h>
#include "core/wheel_speed.h"

using namespace wheelspeed;

void setUp() {}
void tearDown() {}

static const float    PPS_PER_PWM = 3.2f;   // what the controller assumes
static const uint32_t PERIOD_MS   = 20;     // hw_robot measures every 20 ms

struct Motor {
    float gain;            // real speed per PWM, pulses/s
    float tau   = 0.08f;   // seconds to get most of the way to a new speed
    float speed = 0.0f;
    float pos   = 0.0f;
    explicit Motor(float g) : gain(g) {}
    void step(int16_t pwm, float dt) {
        speed += (gain * pwm - speed) * dt / tau;
        pos += speed * dt;
    }
    int32_t enc() const { return static_cast<int32_t>(floorf(pos)); }
};

static Params params() {
    Params p;
    p.ppsPerPwm = PPS_PER_PWM;
    p.refPps    = 450.0f;
    return p;
}

// Simulated clock, ms: run() goes on from where the last one stopped.
static uint32_t clockMs = 0;

// Runs for `seconds`: output() every 1 ms (the follower changes its request often), measure()
// every 20 ms. request(t) gets the time in seconds. Returns the motor's average speed over the
// last `avgS` seconds.
template <typename Request>
static float run(Wheel& w, Motor& m, Request request, float seconds, float avgS) {
    const uint32_t steps   = static_cast<uint32_t>(seconds * 1000.0f + 0.5f);
    const uint32_t avgFrom = steps - static_cast<uint32_t>(avgS * 1000.0f + 0.5f);
    float posAtAvg = 0.0f;
    for (uint32_t i = 0; i < steps; ++i, ++clockMs) {
        if (clockMs % PERIOD_MS == 0) w.measure(m.enc(), clockMs);
        if (i == avgFrom) posAtAvg = m.pos;
        m.step(w.output(request(clockMs / 1000.0f), clockMs), 0.001f);
    }
    return (m.pos - posAtAvg) / avgS;
}

static Wheel startedWheel(const Motor& m) {
    clockMs = 1000;
    Wheel w(params());
    w.start(m.enc(), clockMs);
    return w;
}

void test_weak_wheel_reaches_its_target_speed() {
    Motor m(0.84f * PPS_PER_PWM);             // 16 % weaker than assumed, like the left wheel
    Wheel w = startedWheel(m);
    const float v = run(w, m, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f * 448.0f, 448.0f, v);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f / 0.84f - 1.0f, w.trim());   // about +0.19
}

void test_strong_wheel_is_slowed_down() {
    Motor m(1.10f * PPS_PER_PWM);
    Wheel w = startedWheel(m);
    const float v = run(w, m, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f * 448.0f, 448.0f, v);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f / 1.10f - 1.0f, w.trim());   // about -0.09
}

void test_two_different_wheels_end_up_at_the_same_speed() {
    Motor left(420.0f / 140.0f), right(490.0f / 140.0f);   // 8 Dec, f on the floor
    Wheel wl = startedWheel(left), wr = startedWheel(right);
    const float vl = run(wl, left,  [](float) { return int16_t(140); }, 3.0f, 1.0f);
    const float vr = run(wr, right, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f * vr, vr, vl);
}

// Like line following: 105 and 175 in turns (average 140), each for halfMs.
static void checkZigzag(uint32_t halfMs) {
    Motor m(0.84f * PPS_PER_PWM);
    Wheel w = startedWheel(m);
    auto zigzag = [halfMs](float t) {
        return int16_t((static_cast<uint32_t>(t * 1000.0f + 0.5f) / halfMs) % 2 ? 175 : 105);
    };
    const float v = run(w, m, zigzag, 8.0f, 4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f / 0.84f - 1.0f, w.trim());
    TEST_ASSERT_FLOAT_WITHIN(0.02f * 448.0f, 448.0f, v);
}

void test_zigzag_requests_do_not_bias_the_trim() {
    checkZigzag(150);
    checkZigzag(50);    // switches in step with the 20 ms period: no bias either
    checkZigzag(500);
}

void test_backwards_learns_the_same_trim() {
    Motor m(0.84f * PPS_PER_PWM);
    Wheel w = startedWheel(m);
    const float v = run(w, m, [](float) { return int16_t(-140); }, 3.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f * 448.0f, -448.0f, v);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f / 0.84f - 1.0f, w.trim());   // positive: more power
}

void test_trim_is_kept_for_the_next_move() {
    Motor m(0.84f * PPS_PER_PWM);
    Wheel w = startedWheel(m);
    run(w, m, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    const float trim = w.trim();
    w.start(m.enc(), clockMs);               // a new move
    TEST_ASSERT_EQUAL_FLOAT(trim, w.trim());
    // First output of the new move: the trimmed request, the kp part is limited.
    const int16_t out = w.output(140, clockMs);
    TEST_ASSERT_INT_WITHIN(1, static_cast<int>(140 * (1.0f + trim) + 40.0f + 0.5f), out);
}

void test_zero_request_gives_zero_and_learns_nothing() {
    Motor m(0.84f * PPS_PER_PWM);
    Wheel w = startedWheel(m);
    TEST_ASSERT_EQUAL_INT16(0, w.output(0, clockMs));
    for (int i = 1; i <= 50; ++i) {                          // pushed by hand: it moves
        clockMs += PERIOD_MS;
        w.measure(i * 10, clockMs);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.trim());
    TEST_ASSERT_EQUAL_INT16(0, w.output(0, clockMs));
}

void test_no_learning_while_speeding_up() {
    Motor stalled(0.0f);
    Wheel w = startedWheel(stalled);
    run(w, stalled, [](float) { return int16_t(140); }, 0.1f, 0.05f);   // settleS = 0.15 s
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.trim());
    run(w, stalled, [](float) { return int16_t(140); }, 0.3f, 0.1f);
    TEST_ASSERT_TRUE(w.trim() > 0.0f);
}

void test_stalled_wheel_gets_more_power_but_limited() {
    Motor stalled(0.0f);
    Wheel w = startedWheel(stalled);
    run(w, stalled, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.4f, w.trim());                  // trimLimit
    TEST_ASSERT_EQUAL_INT16(236, w.output(140, clockMs));     // 140 x 1.4 + kpLimit 40
}

void test_output_is_clamped() {
    Motor stalled(0.0f);
    Wheel w = startedWheel(stalled);
    run(w, stalled, [](float) { return int16_t(140); }, 3.0f, 1.0f);
    TEST_ASSERT_EQUAL_INT16(255, w.output(255, clockMs));
    TEST_ASSERT_EQUAL_INT16(-255, w.output(-255, clockMs));
}

void test_reversal_kick_is_limited() {
    Motor m(PPS_PER_PWM);
    Wheel w = startedWheel(m);
    run(w, m, [](float) { return int16_t(140); }, 2.0f, 0.5f);
    // Still rolling forward at full speed, now asked to go backwards: the kp part is at most 40.
    const int16_t out = w.output(-140, clockMs);
    TEST_ASSERT_INT_WITHIN(1, static_cast<int>(-140 * (1.0f + w.trim()) - 40.0f - 0.5f), out);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_weak_wheel_reaches_its_target_speed);
    RUN_TEST(test_strong_wheel_is_slowed_down);
    RUN_TEST(test_two_different_wheels_end_up_at_the_same_speed);
    RUN_TEST(test_zigzag_requests_do_not_bias_the_trim);
    RUN_TEST(test_backwards_learns_the_same_trim);
    RUN_TEST(test_trim_is_kept_for_the_next_move);
    RUN_TEST(test_zero_request_gives_zero_and_learns_nothing);
    RUN_TEST(test_no_learning_while_speeding_up);
    RUN_TEST(test_stalled_wheel_gets_more_power_but_limited);
    RUN_TEST(test_output_is_clamped);
    RUN_TEST(test_reversal_kick_is_limited);
    return UNITY_END();
}
