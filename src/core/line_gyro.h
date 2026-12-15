#pragma once
// Gyro yaw-rate damping while cruising on the black line edge. Pure logic, no Arduino.
#include "config.h"
#include "core/line_follow.h"

namespace linefollow {

// Positive yaw rate is turning left. Only damp normal settled edge tracking; white and crossing
// corrections retain their full steering authority.
class YawDamper {
public:
    void reset() { rate_ = 0.0f; }
    void sample(float dps) { rate_ += cfg::LINE_RATE_FILTER * (dps - rate_); }
    Wheels apply(Wheels w, const Follower& f, uint32_t elapsed) const {
        const auto& p = f.params();
        if (!p.settleMs || elapsed < p.settleMs || f.phase() != Phase::Follow ||
            f.place() != Place::OnEdge) return w;
        const float delta = rate_ * cfg::LINE_RATE_GAIN;
        int16_t d = static_cast<int16_t>(delta + (delta >= 0.0f ? 0.5f : -0.5f));
        if (d > cfg::LINE_RATE_LIMIT) d = cfg::LINE_RATE_LIMIT;
        if (d < -cfg::LINE_RATE_LIMIT) d = -cfg::LINE_RATE_LIMIT;
        return {static_cast<int16_t>(w.left + d), static_cast<int16_t>(w.right - d)};
    }

private:
    float rate_ = 0.0f;
};

}  // namespace linefollow
