#pragma once
// HAL: the only code that touches the hardware (CLAUDE.md, architecture rule 2).
// hal_megapi.cpp implements it on the robot. Modules include this, never Arduino or Makeblock headers.
// It grows one part at a time: links and LED now; motors, encoders and sensors next.

#include <stddef.h>
#include <stdint.h>

namespace hal {

enum Link : uint8_t { USB = 0, BT = 1 };   // USB serial monitor, Bluetooth module (cfg::BT_SERIAL_PORT)

void     init();                           // serial ports and LED; prints a start-up comment on USB
uint32_t nowMs();
uint32_t nowUs();

int  read(Link link);                      // next received byte, or -1 if none (never waits)
void write(Link link, const char* text);   // sends text as it is (never waits for the other side)

void led(bool on);                         // the MegaPi's built-in LED

}  // namespace hal
