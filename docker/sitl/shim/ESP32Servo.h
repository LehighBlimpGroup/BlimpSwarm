#pragma once
#include <Arduino.h>

class ESP32PWM {
public:
    static void allocateTimer(int) {}
};

class Servo {
public:
    void attach(int pin, int lo, int hi) { pin_ = pin; lo_ = lo; hi_ = hi; }
    void setPeriodHertz(int hz);
    void write(int degrees);
    void writeMicroseconds(int us);
private:
    int pin_ = 0, lo_ = 0, hi_ = 0;
};
