#pragma once
#include <Arduino.h>
#define IBUSBM_NOTIMER (-2)
class IBusBM {
public:
    void begin(HardwareSerial&, int) {}
    void loop() {}
    uint16_t readChannel(int i);
};
