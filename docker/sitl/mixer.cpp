// Control allocation of FullBicopter: command -> PWM of the servos and motors -> forces by
// equations (4) and (5) of the paper. No simulation is involved.
#include <cstdio>
#include <cstdlib>

#include "sim.h"
#include "comm/BaseCommunicator.h"
#include "comm/LLC_ESPNow.h"
#include "robot/FullBicopter.h"

int main() {
    world.rng.seed(1);
    if (const char *w = getenv("WIRING")) world.par.boardLabels = std::string(w) != "numbers";
    BaseCommunicator base(new LLC_ESPNow());
    FullBicopter robot;
    robot.startup();
    loadPreferences(getenv("PREFERENCES"));
    sendPreference("bool", "zEn", 0);     // feed-through: no feedback
    sendPreference("bool", "yawEn", 0);
    robot.getPreferences();
    const double d = robot.PDterms.lx;
    const int N = 10000;
    double sq4[4] = {0}, worst[4] = {0}, crossed4[4] = {0}, swapped = 0;
    for (int n = 0; n < N; n++) {
        double c[4] = {world.uniform(-0.6, 0.6), world.uniform(-0.6, 0.6), world.uniform(-0.03, 0.03), world.uniform(-0.05, 0.05)};
        float sensors[Robot::MAX_SENSORS] = {0};
        float u[5] = {1, static_cast<float>(-c[0]), static_cast<float>(c[1]), static_cast<float>(c[2]), static_cast<float>(c[3])};
        robot.control(sensors, u, 5);
        double f[2], a[2];
        rotorForces(f, a);
        // p1 = [0, -d, .], p2 = [0, d, .]: tau_x = y f_z, tau_z = -y f_x
        double got[4] = {f[0] * cos(a[0]) + f[1] * cos(a[1]), f[0] * sin(a[0]) + f[1] * sin(a[1]),
                         d * (f[1] * sin(a[1]) - f[0] * sin(a[0])), d * (f[0] * cos(a[0]) - f[1] * cos(a[1]))};
        // The same with the two motors exchanged
        double x[4] = {f[1] * cos(a[0]) + f[0] * cos(a[1]), f[1] * sin(a[0]) + f[0] * sin(a[1]),
                       d * (f[0] * sin(a[1]) - f[1] * sin(a[0])), d * (f[1] * cos(a[0]) - f[0] * cos(a[1]))};
        for (int i = 0; i < 4; i++) {
            double e = got[i] - c[i];
            sq4[i] += e * e;
            crossed4[i] += (x[i] - c[i]) * (x[i] - c[i]);
            worst[i] = std::max(worst[i], std::abs(e));
        }
        // Equation (11) as printed: f_ix = (fx + (-1)^i tau_z / d) / 2, i = 1, 2
        double f1x = (c[0] - c[3] / d) / 2, f2x = (c[0] + c[3] / d) / 2;
        swapped += std::abs(d * (f1x - f2x) + c[3]);
    }
    const char *name[4] = {"fx", "fz", "tau_x", "tau_z"};
    for (int i = 0; i < 4; i++) printf("mixer,%s,rms,%.5f,max,%.5f\n", name[i], sqrt(sq4[i] / N), worst[i]);
    for (int i = 0; i < 4; i++) printf("mixer,motors_exchanged_%s,rms,%.5f\n", name[i], sqrt(crossed4[i] / N));
    printf("mixer,eq11_as_printed_gives_minus_tau_z,mean_abs_difference,%.2e\n", swapped / N);
    printf("mixer,pwm_hz,servo,%d,%d,motor,%d,%d,nvs_refused_keys,%d\n", pwmHz[D0], pwmHz[D1], pwmHz[D9], pwmHz[D10], refusedKeys);
    return 0;
}
