// Host stand-in for the parts of the Arduino/ESP32 core that BlimpSwarm uses.
// Time is virtual: it only advances inside micros(), millis() and delay().
#pragma once
#include <algorithm>
#include <climits>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define HEX 16
#define OUTPUT 1
#define INPUT 0
#define HIGH 1
#define LOW 0
#define F(s) (s)
#define SERIAL_8N1 0
#define LED_BUILTIN 21
#define D0 1
#define D1 2
#define D2 3
#define D3 4
#define D4 5
#define D5 6
#define D6 43
#define D7 44
#define D8 7
#define D9 8
#define D10 9
#define A2 3
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define sq(x) ((x) * (x))
using std::abs;
using std::max;
using std::min;

unsigned long micros();
unsigned long millis();
void delay(unsigned long ms);
void yield();
long random(long lo, long hi);
long random(long hi);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
void analogWrite(int pin, int value);
int analogRead(int pin);

class String {
public:
    String() {}
    String(const char* s) : s_(s) {}
    String(const char* s, unsigned int n) : s_(s, n) {}
    const char* c_str() const { return s_.c_str(); }
    unsigned int length() const { return s_.size(); }
    bool operator==(const char* o) const { return s_ == o; }
    bool operator!=(const String& o) const { return s_ != o.s_; }
private:
    std::string s_;
};

// The serial monitor: printed only with SITL_SERIAL=1.
class SerialPort {
public:
    void begin(long) {}
    int available() { return 0; }
    int read() { return -1; }
    void out(const std::string& s);
    void print(const char* s) { out(s); }
    void print(const String& s) { out(s.c_str()); }
    void print(double v) { char b[48]; snprintf(b, sizeof b, "%.2f", v); out(b); }
    void print(float v) { print(static_cast<double>(v)); }
    void print(int v, int base = 10) { char b[24]; snprintf(b, sizeof b, base == 16 ? "%X" : "%d", v); out(b); }
    void print(long v) { out(std::to_string(v)); }
    void print(unsigned long v) { out(std::to_string(v)); }
    void print(bool v) { out(v ? "1" : "0"); }
    template <class T> void println(T v) { print(v); out("\n"); }
    void println() { out("\n"); }
};
extern SerialPort Serial;

// UART to the Nicla Vision: a byte written here selects the camera mode.
class HardwareSerial {
public:
    explicit HardwareSerial(int) {}
    void begin(long, int, int, int) {}
    void write(uint8_t b);
};
