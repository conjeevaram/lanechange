#include "../src/stopping.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

double sim_stop(double v, double a, double tau, double b) {
    const double dt = 1e-4;
    double x = 0;
    // phase 1 - keep accelerating at a
    for (int i = 0; i < std::lround(tau / dt); i++) {
        v = std::max(0.0, v + a * dt);
        x += v * dt;
    }
    // phase 2 - braking
    while (v > 0) {
        v = std::max(0.0, v - b * dt);
        x += v * dt;
    }
    return x;
}

int main() {
    struct Case { double v, a, tau, b; };
    const Case cases[] = {
        {25, 0.0, 0.5, 2}, // cruising
        {25, 1.0, 0.5, 2}, // accelerating during p1
        {25, -1.0, 0.5, 2}, // already braking gently
        {5, -12.0, 0.5, 2}, // stops before p1 ends
    };
    for (const Case& c : cases) {
        double formula = stopping_distance(c.v, c.a, c.tau, c.b);
        double sim = sim_stop(c.v, c.a, c.tau, c.b);
        if (std::fabs(formula - sim) > 0.02) {
            std::printf("fail v=%g a=%g: formula %.3f m, sim %.3f m\n", c.v, c.a, formula, sim);
            return 1;
        }
    }
    std::puts("all clear!");
    return 0;
}
