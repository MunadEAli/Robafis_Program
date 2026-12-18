// Close cube tests (src/core/close_cube.h) - run on the PC with:  pio test -e test
// Back up, turn right on the spot: the gripper must never come near the cube, and the arm must end up pointing at it.
#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "core/close_cube.h"
using namespace closecube;

void setUp() {}
void tearDown() {}

static const float PI_F = 3.14159265f;

// Distance from point (px, py) to a 3 cm cube with its middle at (cx, cy), turned by tilt (rad).
static float toCube(float px, float py, float cx, float cy, float tilt) {
    const float dx = px - cx, dy = py - cy;
    const float u = fabsf(dx * cosf(tilt) + dy * sinf(tilt)) - 1.5f;
    const float v = fabsf(-dx * sinf(tilt) + dy * cosf(tilt)) - 1.5f;
    const float ou = u > 0 ? u : 0, ov = v > 0 ? v : 0;
    if (u <= 0 && v <= 0) return u > v ? u : v;   // inside: negative
    return sqrtf(ou * ou + ov * ov);
}

// The robot turns with the arm a little out (the colour sensor's background is measured there first), the jaws taken
// as open (the worst case): x 5..11.5, y from the body to the tips (4.5 cm past the ultrasonic), and the colour sensor
// (6 cm past the ultrasonic) on the arm's line.
static const float ARM_OUT = 130.0f / 95.0f;
static Geometry robot() {
    Geometry g;
    g.sweepR = sweepRadius(g.armX, g.usY, 4.5f, 6.0f, 3.25f, ARM_OUT);
    return g;
}
static float closestGripper(const Geometry& g, float turnRad, float cx, float cy, float tilt) {
    float best = 99;
    const float tips = g.usY + 4.5f + ARM_OUT, sensor = g.usY + 6.0f + ARM_OUT;
    for (float x = 5.0f; x <= 11.51f; x += 0.25f)
        for (float y = g.usY - 2.0f; y <= tips + 0.01f; y += 0.25f) {
            // the robot turned right by turnRad: a robot point (x, y) is on the floor at
            const float fx = x * cosf(turnRad) + y * sinf(turnRad), fy = -x * sinf(turnRad) + y * cosf(turnRad);
            const float d = toCube(fx, fy, cx, cy, tilt);
            if (d < best) best = d;
        }
    const float sx = g.armX * cosf(turnRad) + sensor * sinf(turnRad), sy = -g.armX * sinf(turnRad) + sensor * cosf(turnRad);
    const float d = toCube(sx, sy, cx, cy, tilt);
    return d < best ? d : best;
}

void test_turn_never_touches_the_cube() {
    const Geometry g = robot();
    int n = 0;
    float worst = 99, maxBack = 0, maxTurn = 0, minDist = 99;
    for (float dist = 2.0f; dist < 8.01f; dist += 0.5f)
        for (float behindUs = -4.0f; behindUs <= 8.01f; behindUs += 1.0f) {   // where the robot stopped: cube this far behind the ultrasonic
            const float ahead = g.usX - behindUs;
            const Plan p = plan(g, ahead, dist);
            char msg[80];
            snprintf(msg, sizeof msg, "dist %.1f, %.1f behind the ultrasonic", dist, behindUs);
            TEST_ASSERT_TRUE_MESSAGE(p.ok, msg);
            const float cx = ahead + p.backCm, cy = cubeY(g, dist);
            for (float tilt = 0.0f; tilt < PI_F / 2; tilt += PI_F / 12)
                for (float t = 0.0f; t <= p.turn.turnDeg; t += 1.0f) {
                    const float d = closestGripper(g, t * PI_F / 180, cx, cy, tilt);
                    if (d < worst) worst = d;
                    TEST_ASSERT_TRUE_MESSAGE(d >= g.clearCm - 0.01f, msg);
                }
            // The arm points at the cube's middle after the turn, and the cube is farther along it than heard.
            const float t = p.turn.turnDeg * PI_F / 180;
            const float x2 = cx * cosf(t) - cy * sinf(t), y2 = cx * sinf(t) + cy * cosf(t);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, g.armX, x2);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, g.usY + p.turn.distCm + g.halfCube, y2);
            TEST_ASSERT_TRUE_MESSAGE(p.turn.distCm > dist, msg);
            // Within the arm's reach: jaws' middle 2.5 cm past the ultrasonic with the arm in, 13.4 cm of travel.
            TEST_ASSERT_TRUE_MESSAGE(p.turn.distCm + g.halfCube - 2.5f <= 13.4f, msg);
            if (fabsf(p.backCm) > maxBack) maxBack = fabsf(p.backCm);
            if (p.turn.turnDeg > maxTurn) maxTurn = p.turn.turnDeg;
            if (p.turn.distCm < minDist) minDist = p.turn.distCm;
            ++n;
        }
    printf("close cube: %d stops, gripper never nearer than %.2f cm to the cube in the turn, moves along the line at most %.1f cm, "
           "turns at most %.1f deg, cube then at least %.1f cm from the ultrasonic\n", n, worst, maxBack, maxTurn, minDist);
}

void test_examples() {
    const Geometry g = robot();
    // Heard 5 cm away, stopped with its middle 3 cm behind the ultrasonic.
    Plan p = plan(g, g.usX - 3.0f, 5.0f);
    TEST_ASSERT_TRUE(p.ok);
    printf("heard at 5 cm, 3 cm behind: back %.1f cm, turn %.1f deg right, then %.1f cm away\n", p.backCm, p.turn.turnDeg, p.turn.distCm);
    // Heard 3 cm away, 6 cm behind: it has to back up.
    p = plan(g, g.usX - 6.0f, 3.0f);
    TEST_ASSERT_TRUE(p.ok);
    TEST_ASSERT_TRUE(p.backCm > 3.0f);
    printf("heard at 3 cm, 6 cm behind: back %.1f cm, turn %.1f deg right, then %.1f cm away\n", p.backCm, p.turn.turnDeg, p.turn.distCm);
    // Its middle still 3 cm ahead of the ultrasonic: forward, not back.
    p = plan(g, g.usX + 3.0f, 5.0f);
    TEST_ASSERT_TRUE(p.ok);
    TEST_ASSERT_TRUE(p.backCm < 0.0f);
    printf("heard at 5 cm, 3 cm ahead: back %.1f cm, turn %.1f deg right, then %.1f cm away\n", p.backCm, p.turn.turnDeg, p.turn.distCm);
}

void test_refuses_what_it_cannot_do() {
    Geometry g;
    g.maxBackCm = 5.0f;
    TEST_ASSERT_FALSE(plan(g, 2.0f, 3.0f).ok);    // far behind the arm: would back up too far
    TEST_ASSERT_FALSE(plan(g, 40.0f, 3.0f).ok);   // far ahead: would go forward too far
    TEST_ASSERT_FALSE(aim(g, g.armX, 5.0f).ok);   // level with the arm already: no turn
    g.maxTurnDeg = 10.0f;
    TEST_ASSERT_FALSE(plan(g, 16.0f, 3.0f).ok);   // the turn would be too big
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_turn_never_touches_the_cube);
    RUN_TEST(test_examples);
    RUN_TEST(test_refuses_what_it_cannot_do);
    return UNITY_END();
}
