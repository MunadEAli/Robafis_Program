// HAL on the real MegaPi (ATmega2560). See hal.h.
#include <Arduino.h>
#include "config.h"
#include "hal.h"

static_assert(cfg::BT_SERIAL_PORT == 2 || cfg::BT_SERIAL_PORT == 3, "Bluetooth is on Serial2 or Serial3");

namespace {
HardwareSerial& btSerial = (cfg::BT_SERIAL_PORT == 2) ? Serial2 : Serial3;

HardwareSerial& port(hal::Link link) { return link == hal::BT ? btSerial : Serial; }
}  // namespace

namespace hal {

void init() {
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.begin(cfg::SERIAL_BAUD);
    btSerial.begin(cfg::BT_BAUD);
    // USB only: the Bluetooth side gets nothing but protocol frames.
    Serial.println();
    Serial.println(F("# ColonyAFIS firmware " CFG_FW_VERSION " (" __DATE__ " " __TIME__ ")"));
    Serial.println(F("# HMI protocol v1 (docs/hmi_protocol.md). On USB you may type frames without *CS,"));
    Serial.println(F("# e.g. $START,1  $STOP,2  $RESUME,3  $PING,4  then Enter."));
}

uint32_t nowMs() { return millis(); }
uint32_t nowUs() { return micros(); }

int read(Link link) {
    HardwareSerial& p = port(link);
    return p.available() > 0 ? p.read() : -1;
}

void write(Link link, const char* text) {
    // A frame is at most ~70 bytes and the TX buffer is 64: the 1-2 ms this can wait at 115200
    // baud only happens when a heartbeat and a reply go out together.
    port(link).print(text);
}

void led(bool on) { digitalWrite(LED_BUILTIN, on ? HIGH : LOW); }

}  // namespace hal
