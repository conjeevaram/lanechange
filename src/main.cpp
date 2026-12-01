/*
 * first end to end run, prints closest gap
 * most values here are placeholers for the moment
*/

#include "idm.hpp"
#include "world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

int main() {
    const double dt = 0.05;
    const double t_brake = 5; // leader starts braking
    const double b_hard = 5; // leader braking
    const double t_end = 30;

    IdmParams idm{30, 1.5, 1.5, 2, 2}; // v0, T, a_max, b, s0
    Vehicle leader{0, 25, 5, 9};       // x, v, len, b_max
    Vehicle follower{0, 25, 5, 9};

    // start the follower at the gap it keeps when cruising at its own speed
    double s_eq = (idm.s0 + follower.v * idm.T) / std::sqrt(1 - std::pow(follower.v / idm.v0, 4));
    leader.x = follower.x + s_eq + leader.len;

    double closest = gap(follower, leader);
    for (int i = 0; i * dt < t_end; i++) {
        double t = i * dt;
        double a_leader = t >= t_brake ? -b_hard : 0;
        double a_follower = idm_accel(idm, follower.v, gap(follower, leader), follower.v - leader.v);
        step(leader, a_leader, dt);
        step(follower, a_follower, dt);
        closest = std::min(closest, gap(follower, leader));
        if (closest < 0) break; // collided, stop here
    }
    std::printf("closest gap %.2f m%s\n", closest, closest < 0 ? " (collision)" : "");
}
