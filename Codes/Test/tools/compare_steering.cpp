// Offline sensitivity check for g. Assumes an infinite 10 mm stripe, left eye on black,
// 11 mm eye spacing, 128 mm track, motor lag and independent wheel mismatch.
// Each group has 320 ten-second trials at PWM 120 or 140. Measure after acquisition.
// Early stops and crossings count runs, other metrics pool active samples.
#include "core/line_gyro.h"
#include "config.h"
#include "core/wheel_speed.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <array>

struct Scenarios {
    int lost = 0;
    int crossed = 0;
    double yawSquared = 0;
    double sampleCount = 0;
    double edge = 0;
    double lateralSquared = 0;
};

static void compare(unsigned seed, bool settle, bool gyro = false) {
    std::mt19937 rand(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::array<Scenarios, 3> results{};
    constexpr double dt = .005, wheelTrack = .128, baseRadius = .032, tickM = .24 / (140 * 3.2);
    constexpr double eyeSpace = .011, eyeFront = .12, sensorRight = .013, lineHalf = .005;
    const double limit[] = {.045, .175, .35};
    for (int run = 0; run < 960; ++run) {
        auto& summary = results[run / 320];
        double heading = (unit(rand) * 2 - 1) * limit[run / 320];
        const double leftRadius = baseRadius * (.995 + unit(rand) * .01);
        const double rightRadius = baseRadius * (.955 + unit(rand) * .085);
        const double leftGain = .94 + .12 * unit(rand), rightGain = .8 + .26 * unit(rand);
        const double lag = .07 + .08 * unit(rand);
        const double casterYaw = (unit(rand) * 2 - 1) * .025;
        const double leftEye = -sensorRight + eyeSpace / 2;
        const double rightEye = -sensorRight - eyeSpace / 2;
        double y = -lineHalf - (eyeFront * std::sin(heading) + leftEye * std::cos(heading)) + .005 * unit(rand);
        double leftWheel = 0, rightWheel = 0, encL = 0, encR = 0;
        linefollow::Params p{};
        p.wantEdge = linefollow::Edge::LineUnderLeftEye;
        p.eyesWide = true;
        p.basePwm = (run % 2 == 0 ? 140 : 120);
        p.searchPwm = 130; p.sweepPulses = 96;
        p.softPwm = 10; p.hardPwm = 50;
        p.runMs = 10000; p.lostMs = 800; p.blackMs = 600;
        p.biasPwmPerS = cfg::FOLLOW_BIAS_PWM_PER_S; p.biasMaxPwm = cfg::FOLLOW_BIAS_MAX_PWM;
        p.edgeBiasWeight = cfg::FOLLOW_EDGE_BIAS_WEIGHT;
        p.rescueMs = 200; p.rescuePwm = 25; p.rescue2Ms = 400;
        if (settle) { p.settledSoftPwm = cfg::FOLLOW_SETTLED_SOFT_PWM; p.settleMs = cfg::FOLLOW_SETTLE_MS; }
        linefollow::Follower follower(p);
        follower.start(0, 0, 0);
        wheelspeed::Wheel left, right;
        left.start(0, 0); right.start(0, 0);
        bool crossed = false;
        linefollow::YawDamper damper;
        double previousDps = 0;
        for (int t = 0; t <= 10000; t += 5) {
            const double eyeFwd = eyeFront * std::sin(heading);
            const double side = std::cos(heading);
            const double eyeL = y + eyeFwd + leftEye * side;
            const double eyeR = y + eyeFwd + rightEye * side;
            const int32_t countL = std::lround(encL), countR = std::lround(encR);
            auto wheels = follower.update(t, {std::abs(eyeL) <= lineHalf, std::abs(eyeR) <= lineHalf}, countL, countR);
            if (!follower.active()) break;
            // Ideal gyro sampled at 100 Hz with one control tick of delay.
            if (gyro) {
                if (t % cfg::IMU_PERIOD_MS == 0) damper.sample(previousDps);
                wheels = damper.apply(wheels, follower, follower.followMs());
            }
            if (t % 20 == 0) { left.measure(countL, t); right.measure(countR, t); }
            leftWheel += (leftGain * left.output(wheels.left, t) * 3.2 - leftWheel) * dt / lag;
            rightWheel += (rightGain * right.output(wheels.right, t) * 3.2 - rightWheel) * dt / lag;
            encL += leftWheel * dt;
            encR += rightWheel * dt;
            const double vl = leftWheel * tickM * leftRadius / baseRadius;
            const double vr = rightWheel * tickM * rightRadius / baseRadius;
            const double yaw = (vr - vl) / wheelTrack + casterYaw;
            previousDps = yaw * 180 / 3.1415926536;
            heading += yaw * dt;
            y += (vl + vr) * .5 * std::sin(heading) * dt;
            if (follower.place() == linefollow::Place::Crossed) crossed = true;
            if (t >= cfg::FOLLOW_SETTLE_MS) {
                summary.yawSquared += yaw * yaw;
                summary.lateralSquared += (eyeL + lineHalf) * (eyeL + lineHalf);
                summary.edge += follower.place() == linefollow::Place::OnEdge;
                ++summary.sampleCount;
            }
        }
        if (follower.result() != linefollow::Result::TimeUp) ++summary.lost;
        if (crossed) ++summary.crossed;
    }
    for (unsigned i = 0; i < results.size(); ++i) {
        const auto& summary = results[i];
        std::printf("%u,%s,%.3f,%d,%d,%.2f,%.2f,%.1f\n", seed, gyro ? "gyro" : settle ? "settled" : "baseline",
                    limit[i], summary.lost, summary.crossed,
                    std::sqrt(summary.yawSquared / summary.sampleCount) * 180 / 3.1415926536,
                    std::sqrt(summary.lateralSquared / summary.sampleCount) * 1000.,
                    100 * summary.edge / summary.sampleCount);
    }
}

int main() {
    std::puts("seed,mode,max_start_rad,early_stops,crossings,yaw_rms_deg_s,eye_error_rms_mm,edge_pct");
    for (unsigned seed : {81923u, 724401u}) {
        compare(seed, false);
        compare(seed, true);
        compare(seed, true, true);
    }
}
