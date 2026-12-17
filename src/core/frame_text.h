#pragma once
// Builds the body of one HMI frame in a fixed buffer (no printf, no String: small, same code on the PC).
// Anything past proto::MAX_BODY is cut.
#include <stddef.h>
#include <stdint.h>
#include "core/protocol.h"

namespace proto {

struct Text {
    char   buf[MAX_BODY + 1] = {0};
    size_t len = 0;

    Text& add(const char* s) {
        while (*s && len < MAX_BODY) buf[len++] = *s++;
        buf[len] = '\0';
        return *this;
    }
    Text& add(char c) {
        if (len < MAX_BODY) buf[len++] = c;
        buf[len] = '\0';
        return *this;
    }
    Text& add(uint32_t v) {
        char d[11];
        int n = 0;
        do { d[n++] = static_cast<char>('0' + v % 10); v /= 10; } while (v > 0);
        while (n > 0) add(d[--n]);
        return *this;
    }
    Text& fixed(uint32_t v, uint32_t scale, int decimals) {   // v / scale with `decimals` digits
        add(v / scale).add('.');
        uint32_t frac = v % scale;
        for (int i = 0; i < decimals; ++i) {
            frac *= 10;
            add(static_cast<char>('0' + frac / scale));
            frac %= scale;
        }
        return *this;
    }
};

}  // namespace proto
