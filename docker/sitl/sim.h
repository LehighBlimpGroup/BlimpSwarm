// Simulated blimp, sensors, camera and radio behind the Arduino stand-ins.
//
// STAND-IN: written for the replication, not by the authors. The equations of motion are
// (2)-(5) of the MochiSwarm paper. The paper gives no mass, inertia, arm length or drag, so
// every number in Params is an assumption made before the first run.
#pragma once
#include <cstdint>
#include <random>
#include <string>
#include <vector>

struct Params {
    double mass = 0.374;       // kg: neutral 50-inch foil balloon (0.312 m^3 of air displaced)
    double added = 0.187;      // kg: added mass of a sphere, half of the displaced air
    double trim = 0.0;         // kg: buoyancy minus weight
    double jx = 0.03, jy = 0.03, jz = 0.02;  // kg m^2
    double l = 0.16;           // m: centre of buoyancy above the centre of mass
    double lb = 0.35;          // m: rotor arm below the centre of mass
    double d = 0.10;           // m: rotor to the z axis (the authors' preference "lx")
    double drag = 0.15;        // N s/m
    double dragRP = 0.02, dragY = 0.008;     // N m s/rad
    double motorTau = 0.05;    // s
    double servoRate = 10.5;   // rad/s (60 degrees in 0.1 s)
    double unit = 0.035 * 9.81;  // N per unit command: max_thrust = 35 g in src/act/BLMotor.h
    double servoRange = 360, servoBeta = 180;  // degrees, as in the authors' preferences
    bool armReversed = true;   // FullBicopter negates Fx, so its arm must face backwards
    bool oneServo = false;     // DiffController: one servo tilts both rotors
    // Which motor sits on the arm of which servo. The board (docs/figs/esp_board_front.pdf) prints
    // "servo1" at D0 and "motor1" at D10, which the firmware calls THRUST2. Wired by these labels,
    // the rotor next to servo 1 is on D10. false: paired by the numbers in RawBicopter.cpp.
    bool boardLabels = true;
    double wind = 0.0;         // m/s, standard deviation of a slow random wind
};

struct World {
    Params par;
    double t = 0;              // s
    bool held = true;          // on the ground, held by the operator, until the flight starts
    double p[3] = {0, 0, 0}, v[3] = {0, 0, 0}, q[4] = {1, 0, 0, 0}, w[3] = {0, 0, 0};
    double yaw() const;
    void setYaw(double psi);
    void gondola(double g[3]) const;
    std::vector<std::vector<double>> balloons;   // red target balloons (camera on when present)
    double roomX = 10, roomY = 7.5;              // half size, m (20 m x 15 m in the paper)
    uint16_t channel[10] = {0};                  // last message of the camera
    int cameraMode = 0x40;
    std::mt19937 rng;
    double noise(double sigma);
    double uniform(double lo, double hi);
};
extern World world;
extern int pwmHz[64], servoDeg[64], motorUs[64];
extern int refusedKeys;

void rotorForces(double f[2], double a[2]);        // commanded values, before the actuator lag
void radio(const std::vector<uint8_t>& packet);    // a packet from the ground station
void sendPreference(const std::string& type, const std::string& key, double value);
void sendControl(const std::vector<float>& params);
int loadPreferences(const char* path);
