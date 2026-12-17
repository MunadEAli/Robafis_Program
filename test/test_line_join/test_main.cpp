// Start move tests (src/core/line_join.h) - run on the PC with:  pio test -e test
// A simulated robot on the mat (team frame, cm): the line at y = 35, 1 cm wide, and the zones' border
// at y = 25. Wheels: 0.176 cm/s per PWM with a 0.1 s lag. Eyes 12 cm ahead, 0.8 and 1.8 cm right.
#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "core/line_join.h"
#include "core/line_turn.h"

using namespace linefollow;
using State = LineJoin::State;

void setUp() {}
void tearDown() {}

struct Robot {
    float x, y, a;                 // axle middle, heading in rad (pi/2 = facing the line)
    float vl = 0, vr = 0, dist = 0;
    float track = 13.0f, gainL = 1.0f;   // the real track, and a left wheel that runs faster or slower
    float ballTop = 0;             // highest y the ball reached
    bool  line = true;
    float lag = 0.1f;              // s
    uint32_t t = 0;
    Wheels w{0, 0};

    bool black(float side) const {
        const float ey = y + 12.0f * sinf(a) - side * cosf(a);
        return (line && fabsf(ey - 35.0f) <= 0.5f) || fabsf(ey - 25.0f) <= 0.25f;
    }
    float deg() const { return a * 180.0f / 3.14159265f; }
    void step() {
        const float dt = 0.005f;
        vl += (w.left * 0.176f * gainL - vl) * dt / lag;
        vr += (w.right * 0.176f - vr) * dt / lag;
        const float v = (vl + vr) / 2;
        a += (vr - vl) / track * dt;
        x += v * cosf(a) * dt;
        y += v * sinf(a) * dt;
        dist += v * dt;
        const float b = y + 12.0f * sinf(a);
        if (b > ballTop) ballTop = b;
        t += 5;
    }
    float turnX = 0, farX = 0, usX = 0;   // x of the axle when the turn ends, farthest x; the ultrasonic (14 cm ahead) at the end
    State join(LineJoin& j, LineJoin::Way way = LineJoin::Way::Arc) {
        j.start(t, dist, deg(), way);
        for (int i = 0; i < 4000 && j.active(); ++i) {
            w = j.update(t, dist, deg(), true, {black(0.8f), black(1.8f)});
            step();
            if (x > farX) farX = x;
            if (turnX == 0 && j.state() == State::Settle) turnX = x;
        }
        usX = x + 14.25f * cosf(a);
        return j.state();
    }
};

// gap: from the line sensors to the line.
static Robot at(float gap, float offDeg = 0) {
    Robot r{};
    r.x = 31.25f;
    r.y = 34.5f - gap - 12.0f;
    r.a = (90.0f + offDeg) * 3.14159265f / 180.0f;
    r.track = 13.0f;
    r.gainL = 1.0f;
    r.line = true;
    return r;
}

static Params followParams() {
    Params p{};
    p.wantEdge = Edge::LineUnderLeftEye;
    p.eyesWide = true;
    p.searchPwm = cfg::FOLLOW_SEARCH_PWM;
    p.finePwm = cfg::FOLLOW_SEARCH_FINE_PWM;
    p.searchTimeoutMs = cfg::FOLLOW_SEARCH_TIMEOUT_MS;
    p.eyeGapDeg = cfg::FOLLOW_EYE_GAP_DEG;
    p.sweepDeg = cfg::FOLLOW_SWEEP_DEG;
    p.sweepPulses = cfg::FOLLOW_SWEEP_PULSES;
    p.basePwm = 140;
    p.softPwm = cfg::FOLLOW_SOFT_PWM[0];
    p.hardPwm = cfg::FOLLOW_HARD_PWM[0];
    p.runMs = 3000;
    p.lostMs = cfg::FOLLOW_LOST_MS;
    p.blackMs = cfg::FOLLOW_BLACK_MS;
    p.maxTurnDeg = cfg::FOLLOW_MAX_TURN_DEG;
    p.biasPwmPerS = cfg::FOLLOW_BIAS_PWM_PER_S;
    p.biasMaxPwm = cfg::FOLLOW_BIAS_MAX_PWM;
    p.rescueMs = cfg::FOLLOW_RESCUE_MS;
    p.rescuePwm = cfg::FOLLOW_RESCUE_PWM;
    p.rescue2Ms = cfg::FOLLOW_RESCUE2_MS;
    return p;
}

// nominal: the robot as measured: it must settle on the line without swinging past it.
static void checkJoined(Robot r, bool nominal = false, LineJoin::Way way = LineJoin::Way::Arc) {
    LineJoin j;
    const bool spot = way == LineJoin::Way::Spot;
    TEST_ASSERT_TRUE(r.join(j, way) == State::Done);
    char where[80];
    snprintf(where, sizeof where, "ultrasonic at x %.1f, axle y %.1f, backed up %.1f", r.usX, r.y, r.farX - r.x);
    TEST_MESSAGE(where);
    TEST_ASSERT_TRUE(r.usX < cfg::DEPOSIT_X_MIN[1]);  // still before the middle pick-up area
    TEST_ASSERT_TRUE(spot || r.farX - r.turnX < 2.5f);        // no driving on along the line after the turn
    if (!spot) TEST_ASSERT_FLOAT_WITHIN(1.5f, cfg::JOIN_BACK_CM, r.farX - r.x);
    // The axle is on the line. Put down crooked, it backs up at a slight angle and ends up to 3 cm beside it.
    TEST_ASSERT_FLOAT_WITHIN(nominal ? 1.5f : 3.0f, 35.0f, r.y);
    TEST_ASSERT_FLOAT_WITHIN(12.0f, 0.0f, r.deg());   // facing +x
    TEST_ASSERT_TRUE(r.ballTop < (spot ? 49.0f : 44.0f));   // the quarter circle keeps the ball out of the pick-up areas (45)

    // Line following then finds the stripe and rides it.
    Params p = followParams();
    Follower f(p);
    if (j.onStripe()) f.startOn(r.t, Edge::LineUnderLeftEye, r.deg());
    else              f.start(r.t, 0, 0, r.deg());
    const uint32_t t0 = r.t;
    float right = 0, left = 0;   // deg, the farthest it points to each side of the line in the next 1.5 s
    while (f.active()) {
        if (r.t - t0 < 1500) {
            right = fmaxf(right, -r.deg());
            left  = fmaxf(left, r.deg());
        }
        r.w = f.update(r.t, {r.black(0.8f), r.black(1.8f)}, 0, 0, r.deg());
        r.step();
    }
    char msg[80];
    snprintf(msg, sizeof msg, "farthest right %.1f deg, left %.1f deg, stripe %d", right, left, j.onStripe());
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(j.onStripe());
    if (nominal) {
        TEST_ASSERT_TRUE(right < 5.0f);
        TEST_ASSERT_TRUE(left < 8.0f);
    }
    TEST_ASSERT_TRUE(f.result() == Result::TimeUp);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 35.0f, r.y);
    TEST_ASSERT_TRUE(r.x > 60.0f);
}

void test_joins_the_line() { checkJoined(at(15.5f), true); }

// How long the wheels take to slow down is only known roughly: on 15 Dec they stopped within 0.4 cm (0.02-0.03 s).
void test_wheels_slower_or_faster_to_react() {
    const float lags[] = {0.025f, 0.07f, 0.13f};
    for (uint8_t i = 0; i < 3; ++i) {
        Robot r = at(15.5f);
        r.lag = lags[i];
        checkJoined(r, true);
    }
}

void test_put_down_a_little_wrong() {
    checkJoined(at(13.0f));
    checkJoined(at(18.0f));
    checkJoined(at(15.5f, 5));
    checkJoined(at(15.5f, -5));
}

void test_wheels_not_as_expected() {
    Robot r = at(15.5f);
    r.gainL = 0.92f;
    checkJoined(r);
    r.gainL = 1.08f;
    checkJoined(r);
    r.gainL = 1.0f;
    r.track = 12.0f;
    checkJoined(r);
}

void test_turn_on_the_spot() {
    const auto spot = LineJoin::Way::Spot;
    checkJoined(at(15.5f), true, spot);
    checkJoined(at(13.0f), true, spot);
    checkJoined(at(18.0f), true, spot);
    checkJoined(at(15.5f, 5), false, spot);
    checkJoined(at(15.5f, -5), false, spot);
    for (int i = 0; i < 2; ++i) {
        Robot r = at(15.5f);
        r.lag = i ? 0.13f : 0.025f;
        checkJoined(r, false, spot);
        r.lag = 0.1f;
        r.gainL = i ? 1.08f : 0.92f;
        checkJoined(r, false, spot);
    }
}

// Backing up with wheels that do not turn must end, not wait for ever.
void test_stuck_while_backing() {
    LineJoin j;
    Robot r = at(15.5f);
    j.start(0, 0, r.deg());
    while (j.active() && j.state() != State::Back) {
        r.w = j.update(r.t, r.dist, r.deg(), true, {r.black(0.8f), r.black(1.8f)});
        r.step();
    }
    TEST_ASSERT_TRUE(j.state() == State::Back);
    r.w = j.update(r.t, r.dist, r.deg(), true, {true, false});
    TEST_ASSERT_TRUE(r.w.left < 0 && r.w.right < 0);
    j.update(r.t + cfg::JOIN_ARC_MAX_MS, r.dist, r.deg(), true, {true, false});
    TEST_ASSERT_TRUE(j.state() == State::Failed && j.why() == LineJoin::Why::Stuck);
}

void test_no_line_stuck_and_gyro() {
    LineJoin j;
    Robot r = at(15.5f);
    r.line = false;
    TEST_ASSERT_TRUE(r.join(j) == State::Failed);
    TEST_ASSERT_TRUE(j.why() == LineJoin::Why::NoLine);
    TEST_ASSERT_TRUE(r.dist < cfg::JOIN_MAX_CM + 3);

    j.start(0, 0, 0);                                       // the wheels do not move
    TEST_ASSERT_TRUE(j.update(10, 0, 0, true, {false, false}).left > 0);
    TEST_ASSERT_EQUAL_INT16(0, j.update(cfg::JOIN_STUCK_MS, 0, 0, true, {false, false}).left);
    TEST_ASSERT_TRUE(j.why() == LineJoin::Why::Stuck);

    j.start(0, 0, 0);
    TEST_ASSERT_EQUAL_INT16(0, j.update(10, 0, 0, false, {false, false}).left);
    TEST_ASSERT_TRUE(j.why() == LineJoin::Why::Gyro);

    j.start(0, 0, 0);
    j.cancel();
    TEST_ASSERT_EQUAL_INT16(0, j.update(10, 0, 0, true, {false, false}).left);
}

// 180-deg turn, then follow at once, also when it rolled past the stripe (17 Dec: no turning back any more).
static float turnAndFollow(bool left, float lag, float yOff, float offDeg, bool& rolled) {
    Robot r{};
    r.track = 13.0f;
    r.gainL = 1.0f;
    r.line  = true;
    r.lag   = lag;
    r.x     = 60.0f;
    r.y     = 35.0f + yOff;
    r.a     = (left ? 0.0f : 180.0f) * 3.14159265f / 180.0f + offDeg * 3.14159265f / 180.0f;
    LineTurn t;
    t.start(0, true, left);
    float l = 0, rr = 0;                                   // wheel pulses
    while (t.active()) {
        r.w = t.update(r.t, static_cast<int32_t>(l), static_cast<int32_t>(rr), {r.black(0.8f), r.black(1.8f)}, r.deg(), true);
        r.step();
        l  += r.vl * 0.005f / cfg::DRIVE_CM_PER_PULSE;
        rr += r.vr * 0.005f / cfg::DRIVE_CM_PER_PULSE;
    }
    TEST_ASSERT_TRUE(t.state() == LineTurn::State::Aligned);
    rolled = t.rolledPast();
    Follower f(followParams());
    const float line = left ? 180.0f : 0.0f;
    f.startOn(r.t, Edge::LineUnderLeftEye, r.deg(), t.lineOnFarSide());
    float worst = 0;
    while (f.active()) {
        r.w = f.update(r.t, {r.black(0.8f), r.black(1.8f)}, 0, 0, r.deg());
        r.step();
        worst = fmaxf(worst, fabsf(r.deg() - line));
    }
    TEST_ASSERT_TRUE(f.result() == Result::TimeUp);        // never lost the line
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 35.0f, r.y);
    return worst;
}

void test_follows_after_a_180_turn() {
    int n = 0, past = 0;
    float worst = 0;
    for (int left = 0; left < 2; ++left)
        for (float lag = 0.03f; lag < 0.16f; lag += 0.03f)
            for (float y = -1.0f; y <= 1.01f; y += 0.5f)
                for (float off = -3.0f; off <= 3.01f; off += 1.5f) {
                    bool rolled = false;
                    worst = fmaxf(worst, turnAndFollow(left == 1, lag, y, off, rolled));
                    ++n;
                    past += rolled;
                }
    char msg[100];
    snprintf(msg, sizeof msg, "%d turns, %d rolled past the stripe, farthest from the line's direction %.1f deg", n, past, worst);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(past > 20);
    TEST_ASSERT_TRUE(worst < 20.0f);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_joins_the_line);
    RUN_TEST(test_wheels_slower_or_faster_to_react);
    RUN_TEST(test_put_down_a_little_wrong);
    RUN_TEST(test_wheels_not_as_expected);
    RUN_TEST(test_turn_on_the_spot);
    RUN_TEST(test_stuck_while_backing);
    RUN_TEST(test_follows_after_a_180_turn);
    RUN_TEST(test_no_line_stuck_and_gyro);
    return UNITY_END();
}
