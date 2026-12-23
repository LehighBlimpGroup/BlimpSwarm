#pragma once
#include <Arduino.h>
enum { BMP3_OVERSAMPLING_8X, BMP3_OVERSAMPLING_16X, BMP3_IIR_FILTER_COEFF_7, BMP3_ODR_100_HZ };
class Adafruit_BMP3XX {
public:
    bool begin_I2C() { return true; }
    void setTemperatureOversampling(int) {}
    void setPressureOversampling(int) {}
    void setIIRFilterCoeff(int) {}
    void setOutputDataRate(int) {}
    bool performReading() { return true; }
    float readAltitude(float seaLevel);
    double temperature = 21.0, pressure = 100000.0;
};
