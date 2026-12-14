#pragma once
#include <stdint.h>
// For short equal-forward trials only. Requires matched effective mm per tick.
// Slow the leading side only. Never command more power on a lagging or stuck side.
inline int16_t straightReduction(long lead) {
    return lead <= 1 ? 0 : lead >= 13 ? 24 : static_cast<int16_t>(2*(lead-1));
}
