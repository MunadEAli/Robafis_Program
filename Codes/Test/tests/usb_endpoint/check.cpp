// Build the production endpoint with fake Arduino pins, I2C and serial.
#include "../../src/delivery/usb_delivery.cpp"
#include <cassert>

void transmit(const std::string& data) {
    for (char c : data) Serial.input.push_back(c);
    while (Serial.available()) loop();
}

void receive(const std::string& line) { transmit(line + "\n"); }

int jawDuty() { return pwmPin[cfg::DC_OUT_PWM[cfg::GRIP_DC_OUT]]; }

void stopped() {
    assert(!armed && !referenced && jawDuty() == 0);
    for (auto motor : axes) assert(motor->pwm == 0);
}

void armForTest() {
    receive("INIT 6");
    for (unsigned i = 0; i < 5; ++i) { clockMs += 160; loop(); }
    assert(lightStatus == 1 && lightSeq > 0);
    receive("REF 720 200 200 75");
    receive("ARM");
    assert(armed && jawState == Open);
}

int main() {
    setup();
    stopped();
    receive("ARM");
    receive("D 20 20 0 0");
    stopped();
    receive("?");
    assert(Serial.output.str().find("COLONY_USB_DELIVERY,2,DC4B") != std::string::npos);

    receive("INIT 0");
    receive("JOG 3 50");
    stopped();
    receive("JOG 4 120");
    stopped();
    receive("JOG 4 -40");
    assert(jogging && jawDuty() == 40);
    clockMs += 100;
    loop();
    stopped();

    armForTest();
    receive("D 20 -20 0 0");
    assert(left.pwm == 20 && right.pwm == -20);
    clockMs += 249;
    transmit("D 20"); // no complete command to renew the lease
    assert(armed);
    ++clockMs;
    loop();
    stopped();
    receive(" 20 0 0");
    receive("ARM");
    stopped();

    armForTest();
    rack.ticks = rackZero + 100;
    receive("D 20 20 0 0");
    stopped();
    armForTest();
    receive("D 0 0 0 1");
    assert(jawState == Closing && jawDuty() == 75);
    clockMs += 199;
    receive("D 0 0 0 1");
    assert(jawDuty() == 75);
    ++clockMs;
    loop();
    receive("D 0 0 0 1");
    assert(jawState == EstimatedClosed && jawDuty() == 0);
    receive("D 0 0 0 -1");
    assert(jawState == Opening && jawDuty() == 75);
    clockMs += 200;
    receive("D 0 0 0 -1");
    assert(jawState == Released && jawDuty() == 0);
    receive("D 0 0 0 1");
    assert(jawDuty() == 0);
    receive("!");
    stopped();

    armForTest();
    receive("D 0 0 0 1");
    receive("D 0 0 0 0");
    stopped();
    armForTest();
    transmit(std::string("D 20 20 0 0\0garbage\n", 21));
    stopped();
    armForTest();
    receive("D 30 30 0 0");
    Wire.responding = false;
    clockMs += 40;
    loop();
    stopped();
}
