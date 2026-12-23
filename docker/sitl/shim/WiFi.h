#pragma once
#include <Arduino.h>
#define WIFI_STA 1
class WiFiClass {
public:
    void mode(int) {}
    String macAddress() { return String("00:00:00:00:00:00"); }
};
extern WiFiClass WiFi;
