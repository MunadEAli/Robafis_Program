#include <Arduino.h>
#include <Wire.h>
#include <MeMegaPi.h>
#include <stdio.h>
#include <string.h>
#include "config.h"
#include "core/color_id.h"

namespace {
MeEncoderOnBoard left(cfg::DRIVE_LEFT_SLOT), right(cfg::DRIVE_RIGHT_SLOT), rack(cfg::ARM_SLOT);
MeEncoderOnBoard* const axes[] = {&left, &right, &rack};
constexpr uint8_t jaw = cfg::GRIP_DC_OUT;
enum Jaw : uint8_t { Unknown, Open, Closing, EstimatedClosed, Opening, Released };
Jaw jawState = Unknown;
uint32_t jawStart = 0;
uint16_t closeMs = 0, openMs = 0;
int jawPwm = 0, rackPwm = 0;
bool armed = false, streaming = false, jogging = false, referenced = false;
bool colourReady = false, gyroReady = false, sonarEnabled = false;
bool haveLight = false, ledOn = true, skipLight = true;
uint32_t lastDrive = 0, lastSample = 0, lastPoll = 0, lightAt = 0, lightSeq = 0;
uint32_t jogStart = 0;
uint8_t lightStatus = 0; // 0 unavailable, 1 valid pair, 2 saturated
uint16_t previousLight[4] = {};
float light[4] = {}, background[4] = {};
long rackZero = 0;
int rackLimit = 0;
char frame[64];
size_t used = 0;
bool discard = false;

template <uint8_t I> void count() {
    if (digitalRead(axes[I]->getPortB())) axes[I]->pulsePosPlus();
    else axes[I]->pulsePosMinus();
}

long position(uint8_t i) {
    noInterrupts();
    const long p = axes[i]->getPulsePos();
    interrupts();
    return p;
}

void powerJaws(int pwm) {
    analogWrite(cfg::DC_OUT_PWM[jaw], 0);
    // Direct pin writes preserve the wheel PWM timers.
    digitalWrite(cfg::DC_OUT_DIR1[jaw], pwm > 0 ? HIGH : LOW);
    digitalWrite(cfg::DC_OUT_DIR2[jaw], pwm < 0 ? HIGH : LOW);
    analogWrite(cfg::DC_OUT_PWM[jaw], pwm < 0 ? -pwm : pwm);
}

void halt() {
    armed = jogging = referenced = false;
    jawState = Unknown;
    rackPwm = 0;
    powerJaws(0);
    for (auto motor : axes) motor->setMotorPwm(0);
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) || Wire.requestFrom(addr, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) out[i] = Wire.read();
    return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool enableGyro() {
    uint8_t id = 0;
    return readReg(cfg::IMU_I2C_ADDR, 0x75, &id, 1) && (id & 0x7e) == 0x68
        && writeReg(cfg::IMU_I2C_ADDR, 0x6b, 0) && writeReg(cfg::IMU_I2C_ADDR, 0x1b, 8)
        && writeReg(cfg::IMU_I2C_ADDR, 0x1a, cfg::IMU_DLPF_CFG);
}

bool enableColour() {
    uint8_t id = 0;
    haveLight = false;
    skipLight = true;
    lightStatus = 0;
    ledOn = true;
    digitalWrite(cfg::COLOR_LED_PIN, HIGH);
    return readReg(cfg::COLOR_I2C_ADDR, 0x92, &id, 1) && id == 0xe0
        && writeReg(cfg::COLOR_I2C_ADDR, 0x40, 0xc0) && writeReg(cfg::COLOR_I2C_ADDR, 0x41, 0)
        && writeReg(cfg::COLOR_I2C_ADDR, 0x42, 0x10 | cfg::COLOR_GAIN_BITS)
        && writeReg(cfg::COLOR_I2C_ADDR, 0x44, 2);
}

void pollColour(uint32_t now) {
    if (!colourReady || now - lastPoll < cfg::COLOR_POLL_MS) return;
    lastPoll = now;
    uint8_t valid = 0, bytes[8] = {};
    if (!readReg(cfg::COLOR_I2C_ADDR, 0x42, &valid, 1)) {
        lightStatus = 0;
        haveLight = false;
        return;
    }
    if (!(valid & 0x80)) return;
    if (!readReg(cfg::COLOR_I2C_ADDR, 0x50, bytes, 8)) {
        lightStatus = 0;
        haveLight = false;
        return;
    }
    // Use independent pairs. The first conversion can overlap startup or a bus failure.
    bool saturated = false;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t value = uint16_t(bytes[2*i]) | (uint16_t(bytes[2*i+1]) << 8);
        if (haveLight) {
            saturated |= value == 65535 || previousLight[i] == 65535;
            const long delta = ledOn ? long(value) - previousLight[i] : long(previousLight[i]) - value;
            light[i] = delta > 0 ? delta : 0;
        }
        previousLight[i] = value;
    }
    if (haveLight && !skipLight) {
        lightStatus = saturated ? 2 : 1;
        lightAt = now;
        ++lightSeq;
    } else if (haveLight) {
        skipLight = false;
    }
    haveLight = !haveLight;
    ledOn = !ledOn;
    digitalWrite(cfg::COLOR_LED_PIN, ledOn ? HIGH : LOW);
}

unsigned int rangeMm() {
    if (!sonarEnabled) return 0;
    pinMode(cfg::US_PIN, OUTPUT);
    digitalWrite(cfg::US_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(cfg::US_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(cfg::US_PIN, LOW);
    pinMode(cfg::US_PIN, INPUT);
    return pulseIn(cfg::US_PIN, HIGH, cfg::US_TIMEOUT_US) * 10UL / 58;
}

void sample(uint32_t now) {
    uint8_t gyro[2] = {};
    const bool gyroOk = gyroReady && readReg(cfg::IMU_I2C_ADDR, 0x47, gyro, 2);
    const uint8_t status = now - lightAt <= 900 ? lightStatus : 0;
    if (armed && (!gyroOk || status != 1)) {
        halt();
        Serial.println(F("SENSOR_STOP"));
    }
    const auto kind = referenced && status == 1
        ? colorid::classifyMix(colorid::Params{}, light, background).colour
        : colorid::Colour::None;
    Serial.print(F("S2,"));
    Serial.print(now);
    for (uint8_t i = 0; i < 3; ++i) { Serial.print(','); Serial.print(position(i)); }
    Serial.print(','); Serial.print(uint8_t(jawState));
    Serial.print(','); Serial.print(rangeMm());
    for (float channel : light) { Serial.print(','); Serial.print(uint16_t(channel)); }
    Serial.print(','); Serial.print(status);
    Serial.print(','); Serial.print(armed ? 1 : 0);
    Serial.print(','); Serial.print(int16_t((uint16_t(gyro[0]) << 8) | gyro[1]));
    Serial.print(','); Serial.print(gyroOk ? 1 : 0);
    Serial.print(','); Serial.print(lightSeq);
    Serial.print(','); Serial.println(uint8_t(kind));
}

void command(uint32_t now) {
    if (!strcmp(frame, "?")) { Serial.println(F("COLONY_USB_DELIVERY,2,DC4B")); return; }
    if (!strcmp(frame, "!")) { halt(); Serial.println(F("STOPPED")); return; }
    if (!strcmp(frame, "INIT 0") || !strcmp(frame, "INIT 6")) {
        halt();
        sonarEnabled = frame[5] == '6';
        streaming = true;
        colourReady = enableColour();
        gyroReady = enableGyro();
        Serial.println(colourReady && gyroReady && sonarEnabled ? F("READY") : F("SENSORS_ONLY"));
        return;
    }
    long a, b, c, d;
    char extra;
    if (streaming && !armed && !jogging &&
        sscanf(frame, "REF %ld %ld %ld %ld %c", &a, &b, &c, &d, &extra) == 4 &&
        a >= 40 && a <= cfg::ARM_OUT_MAX_PULSES - 30 - cfg::ARM_STOP_EARLY_PULSES &&
        b >= 100 && b <= cfg::GRIP_TRAVEL_MS && c >= 100 && c <= cfg::GRIP_TRAVEL_MS &&
        d >= 1 && d <= cfg::HW_GRIP_PWM && lightStatus == 1 && now - lightAt <= 900) {
        rackZero = position(2);
        rackLimit = a;
        closeMs = b;
        openMs = c;
        jawPwm = d;
        for (uint8_t i = 0; i < 4; ++i) background[i] = light[i];
        referenced = true;
        jawState = Open;
        Serial.println(F("REFERENCED"));
        return;
    }
    if (streaming && !armed && !jogging &&
        sscanf(frame, "JOG %ld %ld %c", &a, &b, &extra) == 2 &&
        a == 4 && b != 0 && b >= -90 && b <= 90) {
        halt();
        powerJaws(int(b));
        jogging = true;
        jogStart = now;
        Serial.println(F("JOGGING"));
        return;
    }
    if (!strcmp(frame, "ARM") && referenced && !jogging && sonarEnabled && colourReady && gyroReady &&
        !armed && lightStatus == 1 && now - lightAt <= 900 && labs(position(2)-rackZero) <= 3) {
        lastDrive = now;
        armed = true;
        Serial.println(F("ARMED"));
        return;
    }
    if (armed && sscanf(frame, "D %ld %ld %ld %ld %c", &a, &b, &c, &d, &extra) == 4 &&
        a >= -180 && a <= 180 && b >= -180 && b <= 180 && c >= -180 && c <= 180 && d >= -1 && d <= 1) {
        const long extension = (position(2) - rackZero) * cfg::ARM_OUT_SIGN;
        if (((a || b) && (extension > 12 || c || jawState == Opening || jawState == Closing)) ||
            ((jawState == Opening || jawState == Closing) && c) || (d && (a || b || c))) {
            halt();
            Serial.println(F("INTERLOCK_STOP"));
            return;
        }
        axes[0]->setMotorPwm(a);
        axes[1]->setMotorPwm(b);
        rackPwm = (extension >= rackLimit && c > 0) || (extension <= 2 && c < 0) ? 0 : c;
        axes[2]->setMotorPwm(rackPwm);
        if (d == 1 && jawState == Open && !a && !b && !c) {
            jawState = Closing;
            jawStart = now;
            powerJaws(cfg::GRIP_CLOSE_SIGN * jawPwm);
        } else if (d == -1 && jawState == EstimatedClosed && !a && !b && !c) {
            jawState = Opening;
            jawStart = now;
            powerJaws(-cfg::GRIP_CLOSE_SIGN * jawPwm);
        } else if ((jawState == Closing && d != 1) || (jawState == Opening && d != -1)) {
            halt();
            Serial.println(F("JAW_INTERRUPTED"));
            return;
        }
        lastDrive = now;
        return;
    }
    halt();
}
}

void setup() {
    pinMode(cfg::DC_OUT_DIR1[jaw], OUTPUT);
    pinMode(cfg::DC_OUT_DIR2[jaw], OUTPUT);
    pinMode(cfg::DC_OUT_PWM[jaw], OUTPUT);
    halt();
    Serial.begin(cfg::SERIAL_BAUD);
    attachInterrupt(left.getIntNum(), count<0>, RISING);
    attachInterrupt(right.getIntNum(), count<1>, RISING);
    attachInterrupt(rack.getIntNum(), count<2>, RISING);
    pinMode(cfg::COLOR_POWER_PIN, OUTPUT);
    digitalWrite(cfg::COLOR_POWER_PIN, LOW);
    pinMode(cfg::COLOR_LED_PIN, OUTPUT);
    Wire.begin();
    Wire.setWireTimeout(cfg::I2C_TIMEOUT_US, true);
}

void loop() {
    const uint32_t now = millis();
    if (jogging && now - jogStart >= 100) { halt(); Serial.println(F("JOG_END")); }
    if (armed && now - lastDrive >= 250) { halt(); Serial.println(F("WATCHDOG_STOP")); }
    if (armed && ((jawState == Closing && now - jawStart >= closeMs) ||
                  (jawState == Opening && now - jawStart >= openMs))) {
        powerJaws(0);
        jawState = jawState == Closing ? EstimatedClosed : Released;
    }
    // Cut power even if the host misses an encoder boundary between frames.
    if (armed && referenced) {
        const long extension = (position(2) - rackZero) * cfg::ARM_OUT_SIGN;
        if (extension < -8 || extension > rackLimit + 8) {
            halt();
            Serial.println(F("RACK_LIMIT_STOP"));
        } else if ((extension <= 2 && rackPwm < 0) || (extension >= rackLimit && rackPwm > 0)) {
            axes[2]->setMotorPwm(0);
        }
    }
    for (uint8_t budget = 32; budget && Serial.available(); --budget) {
        const char ch = Serial.read();
        if (ch == '\n') {
            frame[used] = 0;
            if (used && !discard) command(now);
            discard = false;
            used = 0;
        } else if (ch != '\r') {
            if (ch >= ' ' && ch <= '~' && used < sizeof(frame)-1 && !discard) frame[used++] = ch;
            else { discard = true; halt(); }
        }
    }
    if (streaming) pollColour(now);
    if (streaming && now - lastSample >= 40) { lastSample = now; sample(now); }
}
