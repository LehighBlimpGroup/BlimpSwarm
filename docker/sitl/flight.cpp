// Runs one unmodified example sketch (setup() and loop()) against the simulated blimp.
// SKETCH is the path of the .ino file, given by the build script.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>

#include "sim.h"
#include "BlimpSwarm.h"
#include "state/nicla/NiclaState.h"

// The Arduino builder writes these prototypes; a plain compiler needs them here.
void recieveCommands();
void paramUpdate();
void updateNiclaParams();
void niclaStateChange(int);
void niclaStateChange(int, int);
void switchBalloon(int);
void switchGoal(int);
void fixClockRate();
#include SKETCH

static std::map<std::string, double> opt = {
    {"seed", 0}, {"time", 60}, {"perturb", 0}, {"wind", 0}, {"balloons", 1}, {"csv", 0}, {"differential", 0}};

static double wrap(double a) { return atan2(sin(a), cos(a)); }

static void perturb() {
    Params &P = world.par;
    double *scaled[] = {&P.mass, &P.added, &P.jx, &P.jy, &P.jz, &P.l, &P.lb, &P.drag, &P.dragRP, &P.dragY, &P.motorTau, &P.unit};
    for (double *x : scaled) *x *= world.uniform(0.7, 1.3);
    P.trim = world.uniform(-0.005, 0.005);
}

static void row(double extra1, double extra2) {
    static double next = 0;
    if (opt["csv"] == 0 || world.t < next) return;
    next = world.t + 0.1;
    printf("csv,%.2f,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f\n", world.t, world.p[0], world.p[1], world.p[2], world.yaw(), extra1, extra2);
}

// Height and yaw steps: absolute set points, sent as the ground station sends them.
static void steps() {
    struct Step { double z, yaw; } plan[] = {{2, 0}, {2, 90}, {3, 90}, {3, -60}, {1.5, -60}};
    double z0 = 0, yaw0 = 0;
    for (const Step &s : plan) {
        double yawD = s.yaw * M_PI / 180, start = world.t;
        double dz = s.z - z0, dyaw = wrap(yawD - yaw0);
        double lastBadZ = 0, lastBadYaw = 0, overZ = 0, overYaw = 0, sumZ = 0, sumYaw = 0, lost = 0;
        int n = 0;
        sendControl({1, 0, static_cast<float>(s.z), 0, static_cast<float>(yawD)});
        while (world.t - start < opt["time"]) {
            loop();
            double t = world.t - start, ez = world.p[2] - s.z, ey = wrap(world.yaw() - yawD);
            lost = std::max(lost, std::abs(ey));
            if (std::abs(ez) > 0.25) lastBadZ = t;
            if (std::abs(ey) > 10 * M_PI / 180) lastBadYaw = t;
            if (dz != 0) overZ = std::max(overZ, ez / dz);
            if (dyaw != 0) overYaw = std::max(overYaw, ey / dyaw);
            if (t > opt["time"] - 10) { sumZ += ez; sumYaw += ey; n++; }
            row(s.z, yawD);
        }
        printf("step,z,%.2f,%.2f,settle,%.2f,overshoot,%.3f,sse,%.3f,yaw,%.0f,%.0f,settle,%.2f,overshoot,%.3f,sse_deg,%.2f\n",
               z0, s.z, lastBadZ, overZ, sumZ / n, yaw0 * 180 / M_PI, s.yaw, lastBadYaw, overYaw, sumYaw / n * 180 / M_PI);
        z0 = s.z;
        yaw0 = yawD;
    }
}

static std::vector<double> newBalloon() {
    return {world.uniform(-2.5, 2.5), world.uniform(-2.5, 2.5), world.uniform(1.7, 2.3)};
}

// Pickup test: balloons in the central 5 m x 5 m, blimp in the central 10 m x 10 m (Sec. V-A).
static void pickup() {
    NiclaConfig *cfg = NiclaConfig::getInstance();
    int attempts = 0, pickups = 0, detections = 0;
    double first = -1, closest = 1e9, start = world.t, inState[4] = {0, 0, 0, 0};
    bool charging = false, used = false;
    for (int i = 0; i < opt["balloons"]; i++) world.balloons.push_back(newBalloon());
    sendControl({3});    // balloon mode, as startAutonomousBall() in RobotControl.py
    int flagOld = 0;
    while (world.t - start < opt["time"]) {
        double before = world.t;
        loop();
        const nicla_t &c = cfg->getConfiguration();
        float fx = behave.params[1];
        bool now = fx == c.fx_charge;
        inState[now ? 2 : (fx == c.fx_togoal ? 1 : (fx == c.fx_levy ? 0 : 3))] += world.t - before;
        if (now && !charging) { attempts++; used = false; }
        charging = now;
        int flag = world.channel[0] & 3;
        if (flag && !flagOld) detections++;
        flagOld = flag;
        double g[3];
        world.gondola(g);
        for (auto &b : world.balloons) {
            double r = sqrt((b[0] - g[0]) * (b[0] - g[0]) + (b[1] - g[1]) * (b[1] - g[1]) + (b[2] - g[2]) * (b[2] - g[2]));
            closest = std::min(closest, r);
            if (charging && !used && r < 0.5) {
                pickups++;
                used = true;
                if (first < 0) first = world.t - start;
                b = newBalloon();    // the operator puts blimp and balloon back
                world.p[0] = world.uniform(-5, 5);
                world.p[1] = world.uniform(-5, 5);
                world.setYaw(world.uniform(-M_PI, M_PI));
                for (int i = 0; i < 3; i++) world.v[i] = world.w[i] = 0;
                break;
            }
        }
        row(behave.params[1], world.channel[0]);
    }
    printf("pickup,seed,%.0f,balloons,%.0f,attempts,%d,pickups,%d,first_s,%.1f,closest_m,%.2f,detections,%d,search_s,%.0f,approach_s,%.0f,charge_s,%.0f,align_s,%.0f\n",
           opt["seed"], opt["balloons"], attempts, pickups, first, closest, detections, inState[0], inState[1], inState[2], inState[3]);
}

int main(int argc, char **argv) {
    std::string scenario = argc > 1 ? argv[1] : "steps";
    for (int i = 2; i + 1 < argc; i += 2) opt[argv[i] + 2] = atof(argv[i + 1]);
    world.rng.seed(static_cast<unsigned>(opt["seed"]) + 1000);
    if (opt["differential"] != 0) { world.par.armReversed = false; world.par.oneServo = true; }
    if (const char *w = getenv("WIRING")) world.par.boardLabels = std::string(w) != "numbers";
    if (opt["perturb"] != 0) perturb();
    setup();
    int n = loadPreferences(getenv("PREFERENCES"));
    sendControl({0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0});    // params[11] = 1: reload
    double start = world.t;
    while (world.t - start < 1) loop();
    if (opt["csv"] != 0) printf("preferences,%d,refused_by_NVS,%d\n", n, refusedKeys);
    world.par.wind = opt["wind"];
    world.held = false;
    if (scenario == "pickup") {
        world.p[0] = world.uniform(-5, 5);
        world.p[1] = world.uniform(-5, 5);
        world.setYaw(world.uniform(-M_PI, M_PI));
        pickup();
    } else {
        steps();
    }
    return 0;
}
