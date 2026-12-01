#pragma once
// COMM: the HMI link (plan, "COMM: HMI link and protocol"; contract in docs/hmi_protocol.md).
// Reads frames from USB and Bluetooth, passes commands to MISSION, answers ACK/NAK, publishes
// STATE on every change and a heartbeat twice a second. Replies go to both links.

#include <stdint.h>
#include "core/mission.h"

namespace comm {

void init();
void update(uint32_t nowMs);
void noteLoopTime(uint32_t loopUs);        // the slowest loop since the last heartbeat is reported
mission::Mission& mission();               // the robot's state (MISSION)

}  // namespace comm
