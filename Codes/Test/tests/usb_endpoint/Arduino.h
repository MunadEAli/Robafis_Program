#pragma once
#include <cstdint>
#include <deque>
#include <sstream>
#include <string>
using byte = uint8_t;
#define F(s) s
enum {LOW, HIGH, INPUT, OUTPUT, RISING};
inline uint32_t clockMs;
inline uint32_t millis() { return clockMs; }
inline void delay(int ms) { clockMs += ms; }
inline void delayMicroseconds(int) {}
inline int digitalRead(int) { return LOW; }
inline int pwmPin[80] = {};
inline void analogWrite(int pin, int value) { pwmPin[pin] = value; }
inline void digitalWrite(int,int) {}
inline void pinMode(int,int) {}
inline unsigned long pulseIn(int,int,unsigned long) { return 580; }
inline void noInterrupts() {}
inline void interrupts() {}
inline void attachInterrupt(int,void (*)(),int) {}
struct SerialDouble {
    std::deque<char> input;
    std::ostringstream output;
    void begin(int) {}
    bool available() { return !input.empty(); }
    int read() { char c=input.front(); input.pop_front(); return c; }
    template<class T> void print(T v) { output<<v; }
    template<class T> void println(T v) { output<<v<<"\n"; }
};
inline SerialDouble Serial;
