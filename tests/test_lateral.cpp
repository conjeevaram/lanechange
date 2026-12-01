// tests the hand derived formulas in lateral.hpp
#include "../src/lateral.hpp"

#include <cmath>
#include <cstdio>

int main() {
    const LateralPath p{3.7, 4};
    const double T = p.duration;

    // starts at 0 and ends at width, with zero lateral speed and accel at both ends
    if (std::fabs(lat_pos(p, 0)) > 1e-12 || std::fabs(lat_pos(p, T) - p.width) > 1e-12 ||
        std::fabs(lat_vel(p, 0)) > 1e-12 || std::fabs(lat_vel(p, T)) > 1e-12 ||
        std::fabs(lat_acc(p, 0)) > 1e-12 || std::fabs(lat_acc(p, T)) > 1e-12) {
        std::puts("FAIL boundary conditions");
        return 1;
    }

    // vel is the slope of pos and acc is the slope of vel, while scanning for the largest acc
    const double h = 1e-5;
    double peak = 0;
    for (int i = 1; i < 10000; i++) {
        double t = T * i / 10000;
        double v_num = (lat_pos(p, t + h) - lat_pos(p, t - h)) / (2 * h);
        double a_num = (lat_vel(p, t + h) - lat_vel(p, t - h)) / (2 * h);
        if (std::fabs(v_num - lat_vel(p, t)) > 1e-6 || std::fabs(a_num - lat_acc(p, t)) > 1e-6) {
            std::printf("FAIL derivative at t=%g\n", t);
            return 1;
        }
        peak = std::fmax(peak, std::fabs(lat_acc(p, t)));
    }
    if (std::fabs(peak - peak_lat_acc(p)) > 1e-6) {
        std::printf("FAIL peak accel: formula %.6f, scan %.6f\n", peak_lat_acc(p), peak);
        return 1;
    }

    // at highway speed the path is nearly straight, so curvature is close to lat_acc / v^2
    const double v = 30;
    for (double t = 0.5; t < T; t += 0.5) {
        double approx = lat_acc(p, t) / (v * v);
        if (std::fabs(curvature(p, v, t) - approx) > 0.01 * std::fabs(approx)) {
            std::printf("FAIL curvature at t=%g\n", t);
            return 1;
        }
    }

    std::puts("all clear!");
}
