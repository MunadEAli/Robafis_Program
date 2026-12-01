// ColonyAFIS robot firmware. Built and uploaded with:  pio run -e megapi -t upload
// Every module has init() and update(now); nothing here waits (CLAUDE.md, architecture rule 3).
//
// Step I0 (plan): the HMI link only. START / STOP / RESUME change the robot's state and are
// reported to the HMI; no motor is driven yet. LED: blinking = RUNNING, steady = stopped (safe).
#include <Arduino.h>
#include "comm.h"
#include "hal.h"

namespace {
uint32_t lastLoopUs = 0;
}

void setup() {
    hal::init();
    comm::init();
    lastLoopUs = hal::nowUs();
}

void loop() {
    const uint32_t nowUs = hal::nowUs();
    comm::noteLoopTime(nowUs - lastLoopUs);
    lastLoopUs = nowUs;

    const uint32_t now = hal::nowMs();
    comm::update(now);

    const bool safe = comm::mission().safe();
    hal::led(safe ? true : ((now / 250) % 2 == 0));   // blink twice a second while RUNNING
}
