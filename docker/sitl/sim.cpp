#include "sim.h"

#include <Adafruit_BMP3XX.h>
#include <Arduino.h>
#include <ESP32Servo.h>
#include <IBusBM.h>
#include <Preferences.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>

#include <fstream>
#include <map>
#include <set>
#include <sstream>

World world;
SerialPort Serial;
TwoWire Wire;
WiFiClass WiFi;
int pwmHz[64], servoDeg[64], motorUs[64];
int refusedKeys = 0;

// ---------------------------------------------------------------- random numbers, geometry
double World::noise(double sigma) { return std::normal_distribution<double>(0, sigma)(rng); }
double World::uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); }
double World::yaw() const {
    return atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
void World::setYaw(double psi) { q[0] = cos(psi / 2); q[1] = q[2] = 0; q[3] = sin(psi / 2); }

static void rotation(double R[3][3]) {
    const double *q = world.q;
    double a = q[0], b = q[1], c = q[2], d = q[3];
    double M[3][3] = {{1 - 2 * (c * c + d * d), 2 * (b * c - a * d), 2 * (b * d + a * c)},
                      {2 * (b * c + a * d), 1 - 2 * (b * b + d * d), 2 * (c * d - a * b)},
                      {2 * (b * d - a * c), 2 * (c * d + a * b), 1 - 2 * (b * b + c * c)}};
    memcpy(R, M, sizeof M);
}
void World::gondola(double g[3]) const {
    double R[3][3];
    rotation(R);
    for (int i = 0; i < 3; i++) g[i] = p[i] - R[i][2] * par.lb;
}

// ---------------------------------------------------------------- actuators
void Servo::setPeriodHertz(int hz) { pwmHz[pin_] = hz; }
void Servo::write(int degrees) { servoDeg[pin_] = degrees; }
void Servo::writeMicroseconds(int us) { motorUs[pin_] = us < lo_ ? lo_ : (us > hi_ ? hi_ : us); }

void rotorForces(double f[2], double a[2]) {
    const Params &P = world.par;
    const bool byLabel = P.boardLabels && !P.oneServo;
    const int servo[2] = {D0, D1}, motor[2] = {byLabel ? D10 : D9, byLabel ? D9 : D10};
    for (int i = 0; i < 2; i++) {
        double grams = 0.042337045 * motorUs[motor[i]] - 46.58244237;   // src/act/BLMotor.h
        f[i] = std::max(0.0, grams / 35.0);
        int k = P.oneServo ? 1 : i;
        double deg = k == 0 ? servoDeg[servo[0]] : 180 - servoDeg[servo[1]];
        a[i] = (deg * P.servoRange / 180.0 - P.servoBeta) * M_PI / 180.0;
    }
}

// ---------------------------------------------------------------- dynamics, equations (2)-(5)
static double force[2] = {0, 0}, angle[2] = {M_PI / 2, M_PI / 2}, windV[2] = {0, 0};

static void dynamics(double h) {
    const Params &P = world.par;
    double f[2], a[2], R[3][3];
    rotorForces(f, a);
    for (int i = 0; i < 2; i++) {
        force[i] += (f[i] - force[i]) * h / P.motorTau;
        double e = a[i] - angle[i], m = P.servoRate * h;
        angle[i] += e > m ? m : (e < -m ? -m : e);
    }
    double s = P.armReversed ? -1 : 1;   // arm turned by 180 degrees about z
    double F[3] = {0, 0, 0}, T[3] = {0, 0, 0};
    for (int i = 0; i < 2; i++) {
        double y = (i == 0 ? -P.d : P.d) * s, z = -P.lb;
        double fx = s * P.unit * force[i] * cos(angle[i]), fz = P.unit * force[i] * sin(angle[i]);
        F[0] += fx;
        F[2] += fz;
        T[0] += y * fz;
        T[1] += z * fx;
        T[2] += -y * fx;
    }
    rotation(R);
    double fb = P.mass * 9.81;
    T[0] += -P.l * R[2][1] * fb;   // (l z_B) x (R^T [0, 0, fb])
    T[1] += P.l * R[2][0] * fb;
    double J[3] = {P.jx, P.jy, P.jz}, D[3] = {P.dragRP, P.dragRP, P.dragY}, *w = world.w, dw[3];
    for (int i = 0; i < 3; i++) {
        int j = (i + 1) % 3, k = (i + 2) % 3;
        dw[i] = (T[i] - D[i] * w[i] - (J[k] - J[j]) * w[j] * w[k]) / J[i];
    }
    for (int i = 0; i < 2; i++) {
        windV[i] += -windV[i] * h / 10 + world.noise(P.wind) * sqrt(2 * h / 10);
    }
    for (int i = 0; i < 3; i++) {
        double air = world.v[i] - (i < 2 ? windV[i] : 0);
        double a_i = (R[i][0] * F[0] + R[i][2] * F[2] + (i == 2 ? P.trim * 9.81 : 0) - P.drag * air) / (P.mass + P.added);
        world.v[i] += a_i * h;
        world.p[i] += world.v[i] * h;
        w[i] += dw[i] * h;
    }
    double q0[4] = {world.q[0], world.q[1], world.q[2], world.q[3]}, *q = world.q;
    q[0] += h / 2 * (-q0[1] * w[0] - q0[2] * w[1] - q0[3] * w[2]);
    q[1] += h / 2 * (q0[0] * w[0] + q0[2] * w[2] - q0[3] * w[1]);
    q[2] += h / 2 * (q0[0] * w[1] - q0[1] * w[2] + q0[3] * w[0]);
    q[3] += h / 2 * (q0[0] * w[2] + q0[1] * w[1] - q0[2] * w[0]);
    double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++) q[i] /= n;
    double lim[3] = {world.roomX, world.roomY, 1e9};
    for (int i = 0; i < 3; i++) {
        double lo = i == 2 ? 0 : -lim[i];
        if (world.p[i] < lo) { world.p[i] = lo; world.v[i] = std::max(0.0, world.v[i]); }
        if (world.p[i] > lim[i]) { world.p[i] = lim[i]; world.v[i] = std::min(0.0, world.v[i]); }
    }
}

// ---------------------------------------------------------------- sensors
static double baro = 0;            // output of the IIR filter of the BMP390
static double lastImu[7] = {1, 0, 0, 0, 0, 0, 0};
static bool imuReady = false;

float Adafruit_BMP3XX::readAltitude(float) { return 100.0 + baro; }
bool BNO08x::getSensorEvent() {
    if (!imuReady) return false;
    imuReady = false;
    for (int i = 0; i < 4; i++) q_[i] = lastImu[i];
    for (int i = 0; i < 3; i++) w_[i] = lastImu[4 + i];
    return true;
}
uint16_t IBusBM::readChannel(int i) { return world.channel[i]; }
void HardwareSerial::write(uint8_t b) { world.cameraMode = b & 0xC0; }

static void sensors100Hz() {
    double g[3];
    world.gondola(g);
    baro += (g[2] + world.par.lb + world.noise(0.02) - baro) / 8;
    double e = world.noise(0.01) / 2, *q = world.q;
    double n[4] = {q[0] - q[3] * e, q[1] + q[2] * e, q[2] - q[1] * e, q[3] + q[0] * e};
    for (int i = 0; i < 4; i++) lastImu[i] = n[i];
    for (int i = 0; i < 3; i++) lastImu[4 + i] = world.w[i] + world.noise(0.01);
    imuReady = true;
}

// Camera: the message format, the flag toggling (1, 2, 1, ...), the 21 x 14 grid, the 0.55/0.45
// smoothing and the 20 frames of memory follow perception_subsystem.py of the authors'
// Blob-detection-and-Tracking repository. The pinhole model and the ideal colour detector
// (5 % missed frames) are ours. x and y are sent mirrored, i.e. for a camera mounted upside
// down: only then do the signs in MoveToGoal.cpp turn and climb towards the target.
static void camera10Hz() {
    static double ux = -1, uy = -1, val = 0;
    static int flag = 0, memory = 0;
    const double W = 240, H = 160, focal = 120 / tan(35 * M_PI / 180), radius = 0.225;
    double R[3][3], g[3];
    rotation(R);
    world.gondola(g);
    bool cell[14][21] = {};
    for (const auto &b : world.balloons) {
        double r[3] = {b[0] - g[0], b[1] - g[1], b[2] - g[2]}, c[3];
        for (int i = 0; i < 3; i++) c[i] = R[0][i] * r[0] + R[1][i] * r[1] + R[2][i] * r[2];
        if (c[0] < 0.2) continue;
        double x = W / 2 - focal * c[1] / c[0], y = H / 2 - focal * c[2] / c[0], rad = focal * radius / c[0];
        for (int i = 0; i < 14; i++)
            for (int j = 0; j < 21; j++)
                if (hypot((j + 0.5) * W / 21 - x, (i + 0.5) * H / 14 - y) < rad) cell[i][j] = true;
    }
    int best = 0, n = 0;
    double sx = 0, sy = 0;
    for (int i = 1; i < 13; i++)
        for (int j = 1; j < 20; j++) {
            int k = 0;
            for (int a = -1; a < 2; a++) for (int b = -1; b < 2; b++) k += cell[i + a][j + b];
            if (k > best) { best = k; n = 0; sx = sy = 0; }
            if (k == best && k > 0) { n++; sx += j + 0.5; sy += i + 0.5; }
        }
    if (best > 0 && world.uniform(0, 1) > 0.05) {
        double x = W - sx / n * W / 21, y = H - sy / n * H / 14;
        if (ux < 0) { ux = x; uy = y; val = best; flag = 1; }
        else { ux = 0.55 * x + 0.45 * ux; uy = 0.55 * y + 0.45 * uy; val = 0.35 * val + 0.65 * best; flag = 3 - flag; }
        memory = 20;
    } else if (--memory <= 0) {
        ux = uy = -1; val = 0; flag = memory = 0;
    }
    uint16_t m[10] = {static_cast<uint16_t>(0x40 | flag), 0, 0, 0, 0, 0, 0, 0, 0, 9999};
    if (flag) {
        m[1] = m[5] = static_cast<uint16_t>(ux);
        m[2] = m[6] = static_cast<uint16_t>(uy);
        m[3] = m[4] = m[7] = m[8] = static_cast<uint16_t>(10 * val);
    }
    memcpy(world.channel, m, sizeof m);
}

// ---------------------------------------------------------------- virtual time
static uint64_t nowUs = 0, simUs = 0;
static void advance(uint64_t us) {
    nowUs += us;
    while (simUs + 1000 <= nowUs) {
        simUs += 1000;
        if (!world.held) dynamics(1e-3);
        world.t = simUs * 1e-6;
        if (simUs % 10000 == 0) sensors100Hz();
        if (simUs % 100000 == 0) camera10Hz();
    }
}
unsigned long micros() { advance(5); return nowUs; }
unsigned long millis() { return nowUs / 1000; }
void delay(unsigned long ms) { advance(ms * 1000ULL); }
void yield() {}
long random(long lo, long hi) { return lo + static_cast<long>(world.rng() % static_cast<unsigned long>(hi - lo)); }
long random(long hi) { return random(0, hi); }
void pinMode(int, int) {}
void digitalWrite(int, int) {}
void analogWrite(int, int) {}
int analogRead(int) { return 2400; }

// ---------------------------------------------------------------- serial monitor, NVS, radio
void SerialPort::out(const std::string &s) {
    static const bool on = getenv("SITL_SERIAL") != nullptr;
    if (on) fputs(s.c_str(), stderr);
}

static std::map<std::string, std::pair<char, std::string>> nvs;
bool Preferences::begin(const char *, bool) { return true; }
size_t Preferences::put(const char *k, char type, const void *p, size_t n) {
    static std::set<std::string> told;
    if (strlen(k) > 15) {
        if (told.insert(k).second) { refusedKeys++; }
        return 0;
    }
    nvs[k] = {type, std::string(static_cast<const char *>(p), n)};
    return n;
}
bool Preferences::get(const char *k, char type, void *p, size_t n) {
    auto it = nvs.find(k);
    if (it == nvs.end() || it->second.first != type || it->second.second.size() != n) return false;
    memcpy(p, it->second.second.data(), n);
    return true;
}
size_t Preferences::getBytesLength(const char *k) {
    auto it = nvs.find(k);
    return it == nvs.end() ? 0 : it->second.second.size();
}
String Preferences::getString(const char *k, const char *d) {
    auto it = nvs.find(k);
    return it == nvs.end() ? String(d) : String(it->second.second.c_str());
}

static esp_now_recv_cb_t onReceive = nullptr;
esp_err_t esp_now_init() { return ESP_OK; }
esp_err_t esp_now_deinit() { return ESP_OK; }
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb) { onReceive = cb; return ESP_OK; }
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t) { return ESP_OK; }
esp_err_t esp_now_send(const uint8_t *, const uint8_t *, size_t) { return ESP_OK; }
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *) { return ESP_OK; }
esp_err_t esp_now_del_peer(const uint8_t *) { return ESP_OK; }

void radio(const std::vector<uint8_t> &packet) {
    const uint8_t mac[6] = {0};
    if (onReceive) onReceive(mac, packet.data(), static_cast<int>(packet.size()));
}
// Same bytes as send_preference() in comm/Serial.py of the authors' ground station.
void sendPreference(const std::string &type, const std::string &key, double value) {
    std::vector<uint8_t> b = {0x68, 0, static_cast<uint8_t>(key.size())};
    b.insert(b.end(), key.begin(), key.end());
    auto add = [&b](const void *p, size_t n) {
        const uint8_t *c = static_cast<const uint8_t *>(p);
        b.insert(b.end(), c, c + n);
    };
    if (type == "int") { b[1] = 1; int32_t v = static_cast<int32_t>(value); add(&v, sizeof v); }
    else if (type == "float") { b[1] = 2; float v = static_cast<float>(value); add(&v, sizeof v); }
    else { b[1] = 4; bool v = value != 0; add(&v, sizeof v); }
    radio(b);
}
void sendControl(const std::vector<float> &params) {
    float c[13] = {0};
    for (size_t i = 0; i < params.size() && i < 13; i++) c[i] = params[i];
    const uint8_t *p = reinterpret_cast<const uint8_t *>(c);
    radio(std::vector<uint8_t>(p, p + sizeof c));
}
int loadPreferences(const char *path) {
    std::ifstream in(path);
    std::string line, type, key;
    double value;
    int n = 0;
    while (std::getline(in, line)) {
        std::istringstream s(line);
        if (line.empty() || line[0] == '#' || !(s >> type >> key >> value)) continue;
        sendPreference(type, key, value);
        n++;
    }
    return n;
}
