#pragma once
#include <stdint.h>

// @ plus three tenths-of-a-second digits, K..T = 0..9. None of these
// characters can trigger a motor command if a packet is split or truncated.
inline uint16_t durationMs(const char* bytes, uint8_t count) {
    if (count != 4 || bytes[0] != '@') return 0;
    uint16_t tenths = 0;
    for (uint8_t i=1; i<4; ++i) {
        if (bytes[i] < 'K' || bytes[i] > 'T') return 0;
        tenths = 10 * tenths + bytes[i] - 'K';
    }
    return tenths >= 5 && tenths <= 200 ? tenths * 100 : 0;
}
