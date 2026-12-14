// Adapt the bench firmware's portable line controller to the Webots wheel pair.
#include "config.h"
#include "straight_balance.h"
#include "core/line_follow.h"
#include "core/wheel_speed.h"

static linefollow::Follower follower;
static wheelspeed::Wheel wheel[2];
static int lastSample, reduction[2];

static int preset=0;
extern "C" void select_preset(int value) {preset = value>=1 && value<=3 ? value-1 : 0;}
extern "C" void begin_trial(int duration) {
    linefollow::Params p{};
    p.wantEdge = linefollow::Edge::LineUnderLeftEye;
    p.eyesWide = cfg::LINE_EYES_WIDER_THAN_LINE;
    p.searchPwm = cfg::FOLLOW_SEARCH_PWM;
    p.sweepPulses = cfg::FOLLOW_SWEEP_PULSES;
    p.basePwm = 140;
    p.softPwm = cfg::FOLLOW_SOFT_PWM[preset];
    p.hardPwm = cfg::FOLLOW_HARD_PWM[preset];
    p.runMs = duration;
    if (duration > 700) p.edgeBiasWeight = cfg::FOLLOW_EDGE_BIAS_WEIGHT;
    if (duration>700 && preset==0) {
        p.settleMs=cfg::FOLLOW_SETTLE_MS;
        p.settledSoftPwm=cfg::FOLLOW_SETTLED_SOFT_PWM;
    }
    p.lostMs = cfg::FOLLOW_LOST_MS;
    p.blackMs = cfg::FOLLOW_BLACK_MS;
    p.biasPwmPerS = cfg::FOLLOW_BIAS_PWM_PER_S;
    p.biasMaxPwm = cfg::FOLLOW_BIAS_MAX_PWM;
    p.rescueMs = cfg::FOLLOW_RESCUE_MS;
    p.rescuePwm = cfg::FOLLOW_RESCUE_PWM;
    p.rescue2Ms = cfg::FOLLOW_RESCUE2_MS;
    follower.setParams(p);
    follower.start(0, 0, 0);
    wheelspeed::Params speed;
    speed.ppsPerPwm = cfg::SPEED_PPS_PER_PWM;
    speed.refPps = cfg::SPEED_PPS_PER_PWM * cfg::HW_PWM_START;
    speed.kp = cfg::SPEED_KP;
    speed.kpLimit = cfg::SPEED_KP_LIMIT;
    speed.ki = cfg::SPEED_KI;
    speed.trimLimit = cfg::SPEED_TRIM_LIMIT;
    speed.filter = cfg::SPEED_FILTER;
    speed.settleS = cfg::SPEED_SETTLE_S;
    lastSample = reduction[0] = reduction[1] = 0;
    for (auto& w : wheel) {
        w.setParams(speed);
        w.resetTrim();
        w.start(0, 0);
    }
}

extern "C" void steer(int line, int ms, int left_black, int right_black, int left_ticks,
                      int right_ticks, int *output) {
    if (line==2 && ms-lastSample>=cfg::SPEED_CTL_PERIOD_MS) {
        reduction[0]=straightReduction(left_ticks-right_ticks);
        reduction[1]=straightReduction(right_ticks-left_ticks);
    }
    const auto demand = line==1 ? follower.update(ms, {bool(left_black), bool(right_black)}, -left_ticks, -right_ticks)
                             : linefollow::Wheels{static_cast<int16_t>(cfg::HW_PWM_START-reduction[0]), static_cast<int16_t>(cfg::HW_PWM_START-reduction[1])};
    output[0] = wheel[0].output(demand.left, ms);
    output[1] = wheel[1].output(demand.right, ms);
    if (ms - lastSample >= cfg::SPEED_CTL_PERIOD_MS) {
        lastSample = ms;
        wheel[0].measure(left_ticks, ms);
        wheel[1].measure(right_ticks, ms);
        output[0] = wheel[0].output(demand.left, ms);
        output[1] = wheel[1].output(demand.right, ms);
    }
}

extern "C" int stop_code() { return static_cast<int>(follower.result()); }
extern "C" float trim(int side) { return wheel[side].trim(); }
extern "C" int occupancy(int index) {
    return index<0 ? follower.followMs() : follower.msIn(static_cast<linefollow::Place>(index));
}
