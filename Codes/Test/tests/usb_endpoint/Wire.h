#pragma once
struct WireDouble {
    bool responding=true, reading=false;
    int reg=0;
    void begin() {}
    void setWireTimeout(int,bool) {}
    void beginTransmission(int) { reading=false; }
    void write(int v) { if (!reading) reg=v; reading=true; }
    int endTransmission(bool=true) { return responding ? 0 : 1; }
    int requestFrom(int,int count) { return count; }
    int read() { return reg==0x92 ? 0xe0 : reg==0x75 ? 0x68 : reg==0x42 ? 0x80 : 1; }
};
inline WireDouble Wire;
