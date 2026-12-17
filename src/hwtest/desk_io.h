#pragma once
// Shared USB + Bluetooth console for the desk-test programs (src/hwtest/*.cpp).
//
// - desk::out() prints to USB and to Bluetooth (cfg::BT_SERIAL_PORT).
// - desk::poll() reads both links. A letter counts as a command only at the start of a line or
//   after a short silence (cfg::CMD_GAP_MS), i.e. when a person typed it.
// - Text that is not a command is shown on USB only and never sent back to Bluetooth. While no
//   phone is connected the Bluetooth module answers whatever it receives with "+ERROR01"; echoing
//   that back would make it answer again forever. Repeated module lines are shown at most every 5 s.
// - Lines starting with '#' are comments, so a saved log can be read as CSV by skipping them.

#include <Arduino.h>

namespace desk {

// Returns true if the letter was a command and was handled.
typedef bool (*Handler)(char c, uint32_t now);

void   begin();
Print& out();
void   poll(uint32_t now, Handler handler);

// HMI frames ($...*CS, src/core/protocol.h), for programs that want them. Each whole, valid frame received
// goes to the handler, never to the letter commands. A program that sets no handler works as before.
typedef void (*FrameHandler)(const char* body, bool fromBt, uint32_t now);
void   onFrames(FrameHandler handler);
void   frame(const char* body, bool usbToo = true);   // sends $<body>*CS to Bluetooth (and USB)
void   btLog(bool on);                                 // false: out() prints to USB only (the HMI wants only frames)

// Ends a reply line with "  (from USB, t=12345 ms)" for the command being handled.
void endReply(uint32_t now);

}  // namespace desk
