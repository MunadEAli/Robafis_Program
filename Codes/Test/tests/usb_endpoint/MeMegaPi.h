#pragma once
class MeEncoderOnBoard {
public:
    explicit MeEncoderOnBoard(int) {}
    int pwm=0;
    long ticks=0;
    void setMotorPwm(int p) { pwm=p; }
    long getPulsePos() { return ticks; }
    int getPortB() { return 0; }
    int getIntNum() { return 0; }
    void pulsePosPlus() {}
    void pulsePosMinus() {}
};
