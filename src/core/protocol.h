#pragma once
// HMI <-> robot frames (plan, "COMM: HMI link and protocol"; full description in docs/hmi_protocol.md).
// Pure logic, no Arduino: tested on the PC by test/test_protocol.
//
// A frame is   $<body>*<CS>\n   where CS is the XOR of every byte of <body>, as two hex digits.
//   Example:   $START,12*hh\n   (hh = checksum of "START,12")
// Commands from the HMI carry a sequence number right after the name: <NAME>,<seq>[,<args>].

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace proto {

constexpr size_t MAX_BODY = 64;   // longest body accepted; longer frames are dropped

inline uint8_t checksum(const char* s, size_t n) {
    uint8_t x = 0;
    for (size_t i = 0; i < n; ++i) x ^= static_cast<uint8_t>(s[i]);
    return x;
}

inline char hexDigit(uint8_t v) { return v < 10 ? static_cast<char>('0' + v) : static_cast<char>('A' + v - 10); }

inline int hexValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Writes "$<body>*CS\n" and a final '\0' into out. Returns the frame length (without the '\0'),
// or 0 if it does not fit in cap bytes.
inline size_t encode(const char* body, char* out, size_t cap) {
    const size_t n = strlen(body);
    if (n + 6 > cap) return 0;   // '$' + body + '*' + 2 hex + '\n' + '\0'
    const uint8_t cs = checksum(body, n);
    out[0] = '$';
    memcpy(out + 1, body, n);
    out[n + 1] = '*';
    out[n + 2] = hexDigit(cs >> 4);
    out[n + 3] = hexDigit(cs & 0x0F);
    out[n + 4] = '\n';
    out[n + 5] = '\0';
    return n + 5;
}

// Reads a byte stream one byte at a time and finds whole frames in it. Bytes outside a frame
// (e.g. the Bluetooth module's "+ERROR01") are ignored. A frame may arrive split over many reads.
class Reader {
public:
    // allowNoChecksum: accept "$START,1\n" without "*CS" (only for frames typed by hand on USB).
    explicit Reader(bool allowNoChecksum = false) : allowNoCs_(allowNoChecksum) {}

    // Returns true when a complete, valid frame has just ended; body() then holds it.
    bool push(char c) {
        if (c == '$') {               // a new frame starts (a broken one before it is dropped)
            if (inFrame_ && len_ > 0) ++bad_;
            inFrame_ = true;
            len_ = 0;
            return false;
        }
        if (!inFrame_ || c == '\r') return false;
        if (c == '\n') {
            inFrame_ = false;
            return finish();
        }
        if (len_ >= MAX_BODY + 3) {   // too long: drop it
            inFrame_ = false;
            ++bad_;
            return false;
        }
        buf_[len_++] = c;
        return false;
    }

    const char* body() const { return buf_; }
    uint16_t badFrames() const { return bad_; }
    bool     inFrame() const { return inFrame_; }   // a frame has started and not ended yet
    void     reset() { inFrame_ = false; len_ = 0; }

private:
    bool finish() {
        buf_[len_] = '\0';
        const char* star = strrchr(buf_, '*');
        if (star == nullptr) {
            if (allowNoCs_ && len_ > 0 && len_ <= MAX_BODY) return true;
            ++bad_;
            return false;
        }
        const size_t n = static_cast<size_t>(star - buf_);
        const int hi = hexValue(star[1]);
        const int lo = hi >= 0 ? hexValue(star[2]) : -1;
        if (n == 0 || n > MAX_BODY || hi < 0 || lo < 0 || star[3] != '\0' ||
            checksum(buf_, n) != static_cast<uint8_t>((hi << 4) | lo)) {
            ++bad_;
            return false;
        }
        buf_[n] = '\0';
        return true;
    }

    char     buf_[MAX_BODY + 4] = {0};
    size_t   len_      = 0;
    bool     inFrame_  = false;
    bool     allowNoCs_;
    uint16_t bad_      = 0;
};

// ---------- Commands from the HMI ----------
enum class Cmd : uint8_t { Start, Stop, Resume, Ping, Cfg, Cal, Man, Unknown };

struct Command {
    Cmd         type   = Cmd::Unknown;
    bool        hasSeq = false;
    uint16_t    seq    = 0;        // 0-65535, chosen by the HMI (normally +1 per command)
    const char* args   = "";       // what follows "<NAME>,<seq>," (only CFG has some)
};

inline bool nameIs(const char* s, size_t n, const char* name) {
    return strlen(name) == n && strncmp(s, name, n) == 0;
}

// body = the text between '$' and '*'. The returned args point into body.
inline Command parseCommand(const char* body) {
    Command c;
    const char* comma = strchr(body, ',');
    const size_t nameLen = comma ? static_cast<size_t>(comma - body) : strlen(body);
    if      (nameIs(body, nameLen, "START"))  c.type = Cmd::Start;
    else if (nameIs(body, nameLen, "STOP"))   c.type = Cmd::Stop;
    else if (nameIs(body, nameLen, "RESUME")) c.type = Cmd::Resume;
    else if (nameIs(body, nameLen, "PING"))   c.type = Cmd::Ping;
    else if (nameIs(body, nameLen, "CFG"))    c.type = Cmd::Cfg;
    else if (nameIs(body, nameLen, "CAL"))    c.type = Cmd::Cal;
    else if (nameIs(body, nameLen, "MAN"))    c.type = Cmd::Man;
    if (comma == nullptr) return c;

    // Sequence number: 1 to 5 digits, value <= 65535.
    const char* p = comma + 1;
    uint32_t v = 0;
    size_t digits = 0;
    while (p[digits] >= '0' && p[digits] <= '9' && digits < 6) {
        v = v * 10 + static_cast<uint32_t>(p[digits] - '0');
        ++digits;
    }
    const char after = p[digits];
    if (digits >= 1 && digits <= 5 && v <= 65535 && (after == '\0' || after == ',')) {
        c.hasSeq = true;
        c.seq    = static_cast<uint16_t>(v);
        c.args   = (after == ',') ? p + digits + 1 : p + digits;
    }
    return c;
}

}  // namespace proto
