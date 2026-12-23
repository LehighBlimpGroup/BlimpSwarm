// I2C bus. Only the ultrasonic sensor talks to it directly, and it is absent
// (the paper does not list one), so no byte is ever available.
#pragma once
#include <Arduino.h>
class TwoWire {
public:
    void begin() {}
    void begin(int, int) {}
    void setClock(long) {}
    void beginTransmission(int) {}
    void write(int) {}
    int endTransmission() { return 0; }
    int requestFrom(int, int) { return 0; }
    int available() { return 0; }
    int read() { return -1; }
};
extern TwoWire Wire;
