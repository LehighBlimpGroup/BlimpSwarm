#pragma once
#include <Wire.h>
#define SENSOR_REPORTID_GYRO_INTEGRATED_ROTATION_VECTOR 0x2A
class BNO08x {
public:
    bool begin(int, TwoWire&) { return true; }
    bool isConnected() { return true; }
    bool softReset() { reset_ = true; return true; }
    bool modeOn() { return true; }
    bool wasReset() { bool r = reset_; reset_ = false; return r; }
    bool enableGyroIntegratedRotationVector() { return true; }
    bool getSensorEvent();
    int getSensorEventID() { return SENSOR_REPORTID_GYRO_INTEGRATED_ROTATION_VECTOR; }
    float getGyroIntegratedRVReal() { return q_[0]; }
    float getGyroIntegratedRVI() { return q_[1]; }
    float getGyroIntegratedRVJ() { return q_[2]; }
    float getGyroIntegratedRVK() { return q_[3]; }
    float getGyroIntegratedRVangVelX() { return w_[0]; }
    float getGyroIntegratedRVangVelY() { return w_[1]; }
    float getGyroIntegratedRVangVelZ() { return w_[2]; }
private:
    bool reset_ = false;
    float q_[4] = {1, 0, 0, 0}, w_[3] = {0, 0, 0};
};
