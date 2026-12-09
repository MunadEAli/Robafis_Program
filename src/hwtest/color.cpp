// Desk test 6 (plan step 6): the colour sensor on the real MegaPi.
// Makeblock Me Color Sensor V1.0 = ROHM BH1745 (red, green, blue and clear channels) over I2C.
//
//   Upload:  pio run -e hw_color -t upload
//   Monitor: pio device monitor -e hw_color          (letters are sent as you type)
//
// Live mode (on at start), about 5 lines a second:
//   L,<t ms>,<R>,<G>,<B>,<C>                 raw 16-bit counts, C = clear (overall brightness)
// m measures the object in front of the sensor cfg::COLOR_SAMPLES times. Every reading is printed,
// then one summary line, the colour's "fingerprint" with the brightness divided out:
//   C,<k>,<i>,<R>,<G>,<B>,<C>                reading i of measurement k
//   M,<k>,<n>,<R>,<G>,<B>,<C>,<r>,<g>,<b>,<r sd>,<g sd>,<b sd>,<C min>,<C max>
//     r = R / C (likewise g, b), averaged over the n readings; sd = how much it varied.
// d does the same with the LEDs on, then again with the LEDs off (room light only), and subtracts:
//   M,...  LEDs on (as above)    O,<k>,<i>,...  readings with the LEDs off    MO,...  their summary
//   D,<k>,<R>,<G>,<B>,<C>,<r>,<g>,<b>         on minus off: only the light our own LEDs sent back
// x changes the gain x1 -> x2 -> x16. Higher gain = bigger numbers for the same light; a channel
// that reaches 65535 is saturated (clipped) and the program warns.
//
// Commands: g live on/off, m measure, d measure on/off/difference, x gain, l LEDs on/off,
//           i I2C scan, v version, h help
// Lines starting with '#' are comments: a saved log reads as CSV once they are skipped.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"
#include "desk_io.h"

static_assert(cfg::COLOR_PORT != cfg::US_PORT,
              "The ultrasonic is on the colour sensor's port: plug the colour sensor into another "
              "port (6, 7 or 8) and set cfg::COLOR_PORT in config.h");

namespace {

// BH1745 registers (datasheet; same values as Makeblock's MeColorSensor.h).
constexpr uint8_t REG_SYSTEM_CONTROL = 0x40;
constexpr uint8_t REG_MODE_CONTROL1  = 0x41;
constexpr uint8_t REG_MODE_CONTROL2  = 0x42;
constexpr uint8_t REG_MODE_CONTROL3  = 0x44;
constexpr uint8_t REG_RED_LSB        = 0x50;   // R, G, B, C: 8 bytes, little-endian pairs
constexpr uint8_t REG_MANUFACTURER   = 0x92;
constexpr uint8_t MANUFACTURER_ROHM  = 0xE0;
constexpr uint8_t MODE2_MEASURE_ON   = 0x10;
// MODE_CONTROL2 bits 1-0: 00 = x1, 01 = x2, 10 = x16 (datasheet).
constexpr uint8_t GAIN_VALUE[3] = {1, 2, 16};
constexpr uint8_t GAIN_BITS[3]  = {0x00, 0x01, 0x02};

Print& out = desk::out();

bool     live       = true;
bool     ledsOn     = true;
bool     sensorOk   = false;
uint8_t  gainIdx    = 0;      // index into GAIN_VALUE
uint32_t lastReadMs = 0;

// Statistics of one batch of readings.
struct Acc {
    uint8_t  n;
    float    sumR, sumG, sumB, sumC, sqR, sqG, sqB;   // ratios r, g, b (and raw C)
    float    rawR, rawG, rawB;                        // raw counts, for the raw means
    uint16_t cMin, cMax;
    uint8_t  saturated;                               // readings with a channel at 65535

    void reset() {
        *this = Acc{};
        cMin = 0xFFFF;
    }
    void add(uint16_t R, uint16_t G, uint16_t B, uint16_t C) {
        if (R == 0xFFFF || G == 0xFFFF || B == 0xFFFF || C == 0xFFFF) ++saturated;
        if (C == 0) return;
        const float r = static_cast<float>(R) / C;
        const float g = static_cast<float>(G) / C;
        const float b = static_cast<float>(B) / C;
        sumR += r;  sqR += r * r;
        sumG += g;  sqG += g * g;
        sumB += b;  sqB += b * b;
        sumC += C;
        rawR += R;  rawG += G;  rawB += B;
        if (C < cMin) cMin = C;
        if (C > cMax) cMax = C;
        ++n;
    }
};
Acc accOn, accOff;

// Measurement in progress (m or d).
enum class Phase : uint8_t { Idle, Settle, Collect };
Phase    phase      = Phase::Idle;
bool     diffMode   = false;   // d: a LEDs-off batch follows the LEDs-on batch
bool     stageOff   = false;   // collecting the LEDs-off batch
uint8_t  settleLeft = 0;
uint8_t  collectLeft = 0;
uint16_t measureK   = 0;

bool writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(cfg::COLOR_I2C_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t start, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(cfg::COLOR_I2C_ADDR);
    Wire.write(start);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(cfg::COLOR_I2C_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

void setLeds(bool on) { digitalWrite(cfg::COLOR_LED_PIN, on ? HIGH : LOW); }

bool writeGain() { return writeReg(REG_MODE_CONTROL2, MODE2_MEASURE_ON | GAIN_BITS[gainIdx]); }

// Powers the board, checks the chip answers, and starts continuous 160 ms measurements.
bool initSensor() {
    digitalWrite(cfg::COLOR_POWER_PIN, LOW);     // sensor on
    setLeds(ledsOn);
    delay(10);                                   // setup only: let the chip power up

    uint8_t id = 0;
    if (!readRegs(REG_MANUFACTURER, &id, 1)) {
        out.println(F("# colour sensor: no answer at I2C 0x38 (try i to scan; check the cable and port)"));
        return false;
    }
    out.print(F("# colour sensor: manufacturer id 0x"));
    out.print(id, HEX);
    out.println(id == MANUFACTURER_ROHM ? F(" (ROHM BH1745, as expected)") : F(" (unexpected!)"));

    return writeReg(REG_SYSTEM_CONTROL, 0xC0)    // software reset + interrupt reset
        && writeReg(REG_MODE_CONTROL1, 0x00)     // 160 ms per measurement
        && writeGain()                           // measuring on, current gain
        && writeReg(REG_MODE_CONTROL3, 0x02);    // datasheet: must be written as 0x02
}

void printHelp() {
    out.println(F("# L,t_ms,R,G,B,C = live raw reading (C = clear, overall brightness)"));
    out.println(F("# C,k,i,R,G,B,C = reading i of measurement k (O = with the LEDs off)"));
    out.println(F("# M,k,n,R,G,B,C,r,g,b,r_sd,g_sd,b_sd,C_min,C_max = summary, r = R/C etc. (MO = LEDs off)"));
    out.println(F("# D,k,R,G,B,C,r,g,b = LEDs on minus LEDs off (room light removed)"));
    out.println(F("# Commands: g live on/off, m measure, d measure on/off/difference, x gain x1/x2/x16,"));
    out.println(F("#           l LEDs on/off, i I2C scan, v version, h help"));
}

void scanI2c(uint32_t now) {
    out.print(F("# I2C devices found:"));
    uint8_t found = 0;
    for (uint8_t a = 1; a < 127; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            out.print(F(" 0x"));
            out.print(a, HEX);
            ++found;
        }
    }
    if (found == 0) out.print(F(" none"));
    desk::endReply(now);
}

float sd(float sumSq, float sum, uint8_t n) {
    if (n < 2) return 0.0f;
    const float mean = sum / n;
    const float var  = sumSq / n - mean * mean;
    return var > 0.0f ? sqrtf(var) : 0.0f;
}

void printSummary(const __FlashStringHelper* tag, const Acc& a) {
    out.print(tag);
    out.print(',');
    out.print(measureK);
    out.print(',');
    out.print(a.n);
    if (a.n == 0) {
        out.println(F(",,,,,,,,,,,,"));
        return;
    }
    // Raw means, then the brightness-free fingerprint r, g, b with its spread.
    out.print(',');
    out.print(a.rawR / a.n, 0);
    out.print(',');
    out.print(a.rawG / a.n, 0);
    out.print(',');
    out.print(a.rawB / a.n, 0);
    out.print(',');
    out.print(a.sumC / a.n, 0);
    out.print(',');
    out.print(a.sumR / a.n, 4);
    out.print(',');
    out.print(a.sumG / a.n, 4);
    out.print(',');
    out.print(a.sumB / a.n, 4);
    out.print(',');
    out.print(sd(a.sqR, a.sumR, a.n), 4);
    out.print(',');
    out.print(sd(a.sqG, a.sumG, a.n), 4);
    out.print(',');
    out.print(sd(a.sqB, a.sumB, a.n), 4);
    out.print(',');
    out.print(a.cMin);
    out.print(',');
    out.println(a.cMax);
    if (a.saturated > 0) {
        out.print(F("# WARNING: "));
        out.print(a.saturated);
        out.println(F(" readings saturated (65535): lower the gain with x"));
    }
}

// On minus off, from the raw means: only the light our own LEDs sent back.
void printDiff() {
    out.print(F("D,"));
    out.print(measureK);
    if (accOn.n == 0 || accOff.n == 0) {
        out.println(F(",,,,,,,"));
        return;
    }
    const float R = accOn.rawR / accOn.n - accOff.rawR / accOff.n;
    const float G = accOn.rawG / accOn.n - accOff.rawG / accOff.n;
    const float B = accOn.rawB / accOn.n - accOff.rawB / accOff.n;
    const float C = accOn.sumC / accOn.n - accOff.sumC / accOff.n;
    out.print(',');
    out.print(R, 1);
    out.print(',');
    out.print(G, 1);
    out.print(',');
    out.print(B, 1);
    out.print(',');
    out.print(C, 1);
    if (C < 1.0f) {
        out.println(F(",,,"));
        out.println(F("# the LEDs add almost nothing here: too far, or raise the gain with x"));
        return;
    }
    out.print(',');
    out.print(R / C, 4);
    out.print(',');
    out.print(G / C, 4);
    out.print(',');
    out.println(B / C, 4);
}

// Starts a batch: LEDs set, a few readings thrown away so the chip's current 160 ms
// measurement (which may have started before the change) is not used.
void startBatch(bool off) {
    stageOff = off;
    setLeds(!off);
    (off ? accOff : accOn).reset();
    settleLeft  = cfg::COLOR_SETTLE_READS;
    collectLeft = cfg::COLOR_SAMPLES;
    phase       = Phase::Settle;
}

void startMeasure(bool diff, uint32_t now) {
    ++measureK;
    diffMode = diff;
    startBatch(false);
    out.print(F("# measuring "));
    out.print(cfg::COLOR_SAMPLES);
    out.print(diff ? F(" readings with the LEDs on, then off") : F(" readings"));
    out.print(F(", gain x"));
    out.print(GAIN_VALUE[gainIdx]);
    out.print(F(", k = "));
    out.print(measureK);
    desk::endReply(now);
}

void batchDone() {
    if (!stageOff) {
        printSummary(F("M"), accOn);
        if (diffMode) {
            startBatch(true);
            return;
        }
    } else {
        printSummary(F("MO"), accOff);
        printDiff();
    }
    phase = Phase::Idle;
    setLeds(ledsOn);
}

bool handle(char c, uint32_t now) {
    const bool busy = (phase != Phase::Idle);
    switch (c) {
        case 'g':
            live = !live;
            out.print(live ? F("# live ON") : F("# live OFF"));
            desk::endReply(now);
            return true;
        case 'm':
        case 'd':
            if (!busy) startMeasure(c == 'd', now);
            return true;
        case 'x':
            if (busy) return true;
            gainIdx = (gainIdx + 1) % 3;
            if (sensorOk) sensorOk = writeGain();
            out.print(F("# gain x"));
            out.print(GAIN_VALUE[gainIdx]);
            desk::endReply(now);
            return true;
        case 'l':
            if (busy) return true;
            ledsOn = !ledsOn;
            setLeds(ledsOn);
            out.print(ledsOn ? F("# LEDs ON") : F("# LEDs OFF"));
            desk::endReply(now);
            return true;
        case 'i':
            scanI2c(now);
            if (!sensorOk) sensorOk = initSensor();   // try again after a scan
            return true;
        case 'v':
            out.print(F("# VER," CFG_FW_VERSION ",hw_color," __DATE__ " " __TIME__));
            desk::endReply(now);
            return true;
        case 'h':
        case '?':
            printHelp();
            return true;
        default:
            return false;
    }
}

void printReading(char tag, uint16_t i, uint16_t R, uint16_t G, uint16_t B, uint16_t C, uint32_t now) {
    out.print(tag);
    out.print(',');
    if (tag == 'L') {
        out.print(now);
    } else {
        out.print(measureK);
        out.print(',');
        out.print(i);
    }
    out.print(',');
    out.print(R);
    out.print(',');
    out.print(G);
    out.print(',');
    out.print(B);
    out.print(',');
    out.println(C);
}

}  // namespace

void setup() {
    desk::begin();
    pinMode(cfg::COLOR_LED_PIN, OUTPUT);
    pinMode(cfg::COLOR_POWER_PIN, OUTPUT);
    Wire.begin();
    Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);

    out.println();
    out.print(F("# ColonyAFIS hw_color " CFG_FW_VERSION ": desk test 6, colour sensor on port "));
    out.print(cfg::COLOR_PORT);
    out.print(F(" (LED pin "));
    out.print(cfg::COLOR_LED_PIN);
    out.print(F(", power pin "));
    out.print(cfg::COLOR_POWER_PIN);
    out.println(F(")"));
    printHelp();
    sensorOk = initSensor();
    lastReadMs = millis();
}

void loop() {
    const uint32_t now = millis();
    desk::poll(now, handle);

    if (!sensorOk || now - lastReadMs < cfg::COLOR_PERIOD_MS) return;
    lastReadMs = now;

    uint8_t b[8];
    if (!readRegs(REG_RED_LSB, b, sizeof(b))) {
        out.println(F("# read failed (sensor unplugged?) - i to retry"));
        sensorOk = false;
        phase = Phase::Idle;
        setLeds(ledsOn);
        return;
    }
    const uint16_t R = b[0] | (b[1] << 8);
    const uint16_t G = b[2] | (b[3] << 8);
    const uint16_t B = b[4] | (b[5] << 8);
    const uint16_t C = b[6] | (b[7] << 8);

    switch (phase) {
        case Phase::Idle:
            if (live) printReading('L', 0, R, G, B, C, now);
            break;
        case Phase::Settle:
            if (--settleLeft == 0) phase = Phase::Collect;
            break;
        case Phase::Collect: {
            const uint16_t i = cfg::COLOR_SAMPLES - collectLeft + 1;
            printReading(stageOff ? 'O' : 'C', i, R, G, B, C, now);
            (stageOff ? accOff : accOn).add(R, G, B, C);
            if (--collectLeft == 0) batchDone();
            break;
        }
    }
}
