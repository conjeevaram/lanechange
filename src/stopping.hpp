/*
 * Distance a vehicle covers from [deciding to stop -> stopped]
 * Phase 1 LATENCY: the vehicle takes some time to react, so it continues at its
                    current accel for tau seconds
 * Phase 2 BRAKING: constant deceleration b until speed is zero
                    from v^2 = 2 b*d, braking from speed w takes w^2 / (2*b)

 * just implementing it here in the hpp for simplicity, might add a cpp later
*/

#pragma once

inline double stopping_distance(double v, double a, double tau, double b) {
    double v_after = v + a * tau;
    if (v_after < 0) return -v * v / (2 * a); // this means that a < 0 so it alr stopped in p1
    return v * tau + 0.5 * a * tau * tau + v_after * v_after / (2 * b);
}
