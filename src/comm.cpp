// COMM: see comm.h. No Arduino headers: hardware goes through hal.h.
#include "comm.h"
#include <string.h>
#include "config.h"
#include "core/protocol.h"
#include "hal.h"

namespace comm {
namespace {

proto::Reader    readers[2] = {proto::Reader(true), proto::Reader(false)};   // USB may skip *CS
mission::Mission robot;
mission::State   lastPublished = mission::State::Boot;
uint32_t         lastHbMs  = 0;
uint32_t         loopMaxUs = 0;

// Small text builder (no printf: keeps flash and SRAM small, same code on the PC).
struct Text {
    char   buf[proto::MAX_BODY + 1];
    size_t len = 0;

    Text& add(const char* s) {
        while (*s && len < proto::MAX_BODY) buf[len++] = *s++;
        buf[len] = '\0';
        return *this;
    }
    Text& add(char c) {
        if (len < proto::MAX_BODY) buf[len++] = c;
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

void send(const Text& body) {
    char frame[proto::MAX_BODY + 8];
    if (proto::encode(body.buf, frame, sizeof(frame)) == 0) return;
    hal::write(hal::USB, frame);
    hal::write(hal::BT, frame);
}

void publishState() {
    if (robot.state() == lastPublished) return;
    lastPublished = robot.state();
    Text t;
    t.add("STATE,").add(mission::stateName(lastPublished)).add(',').add(robot.safe() ? "1" : "0");
    send(t);
}

void handle(const char* body) {
    const proto::Command cmd = proto::parseCommand(body);
    const mission::Reply r = robot.onCommand(cmd);
    Text t;
    t.add(r.ack ? "ACK," : "NAK,");
    if (cmd.hasSeq) t.add(static_cast<uint32_t>(cmd.seq));
    else            t.add('-');
    if (!r.ack) t.add(',').add(r.reason);
    send(t);
    publishState();
}

void heartbeat(uint32_t now) {
    // HB,<t s>,<x cm>,<state>,<loop max ms>; x is "-" until odometry exists.
    Text t;
    t.add("HB,").fixed(now, 1000, 1).add(",-,").add(mission::stateName(robot.state())).add(',');
    t.fixed(loopMaxUs, 1000, 2);
    send(t);
    loopMaxUs = 0;
}

}  // namespace

void init() {
    robot.bootDone();
    publishState();   // STATE,READY,1
    lastHbMs = hal::nowMs();
}

void update(uint32_t now) {
    for (uint8_t l = 0; l < 2; ++l) {
        const hal::Link link = static_cast<hal::Link>(l);
        int c;
        while ((c = hal::read(link)) >= 0) {
            if (readers[l].push(static_cast<char>(c))) handle(readers[l].body());
        }
    }

    // No motors are driven yet, so a stop is complete at once and recovery has nothing to do.
    // When DRIVE/ARM exist, SAFETY calls motorsStopped() once the wheels and arm are still.
    robot.motorsStopped();
    publishState();
    robot.recoveryDone();
    publishState();

    if (now - lastHbMs >= cfg::HEARTBEAT_PERIOD_MS) {
        lastHbMs = now;
        heartbeat(now);
    }
}

void noteLoopTime(uint32_t loopUs) {
    if (loopUs > loopMaxUs) loopMaxUs = loopUs;
}

mission::Mission& mission() { return robot; }

}  // namespace comm
