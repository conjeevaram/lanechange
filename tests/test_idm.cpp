/*
 * following at the same speed, accel should be 0 at the gap
*/

#include "../src/idm.hpp"

#include <cmath>
#include <cstdio>

int main() {
    IdmParams p{30, 1.5, 1.5, 2, 2}; // v0, T, a_max, b, s0 - these are arbitrary
    double v = 20; // current speed
    double s_e = (p.s0 + v * p.T) / std::sqrt(1 - std::pow(v / p.v0, 4)); // equilibrium gap
    double a = idm_accel(p, v, s_e, 0); // dv = 0, same speed as leader
    if (std::fabs(a) > 1e-9) {
        std::printf("fail: accel %g at equilibrium gap %.3f m\n", a, s_e);
        return 1;
    }
    std::puts("all clear!");
    return 0;
}
