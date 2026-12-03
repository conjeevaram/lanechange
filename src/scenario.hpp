/*
 * this file contains everything random about a run, sampled from a seed
 * same seed guarantees same scenario
*/

#pragma once

#include "idm.hpp"
#include "rng.hpp"
#include "vehicles.hpp"
#include "world.hpp"

#include <algorithm>
#include <cmath>

struct Scenario {
    IdmParams follower; // driver behind the leader
    VehicleSpec follower_spec;
    VehicleSpec leader_spec;
    double v_leader;    // leader cruising speed
    double t_brake;     // when the leader starts braking
    double b_hard;      // how hard the leader brakes
};

inline Scenario sample_scenario(Rng& rng) {
    Scenario sc;
    sc.follower.v0 = uniform(rng, 30, 34); // stays above v_leader so the equilibrium gap exists
    sc.follower.T = uniform(rng, 1.0, 2.5);
    sc.follower.a_max = uniform(rng, 1.0, 2.0);
    sc.follower.b = uniform(rng, 1.5, 3.0);
    sc.follower.s0 = 2;
    sc.follower_spec = car;
    sc.leader_spec = car;
    sc.v_leader = uniform(rng, 20, 28);
    sc.t_brake = uniform(rng, 2, 10);
    sc.b_hard = uniform(rng, 3, 9);
    return sc;
}

struct Result {
    double closest_gap; // smallest bumper gap seen
    bool collided;
};

// leader cruises, then brakes hard until stopped - follower is driven by IDM
inline Result run(const Scenario& sc) {
    const double dt = 0.05;
    const double t_end = 40;

    Vehicle leader{0, sc.v_leader, sc.leader_spec.len, sc.leader_spec.b_max};
    Vehicle follower{0, sc.v_leader, sc.follower_spec.len, sc.follower_spec.b_max};

    // start the follower at the gap it keeps when cruising at this speed
    const IdmParams& p = sc.follower;
    double s_eq = (p.s0 + follower.v * p.T) / std::sqrt(1 - std::pow(follower.v / p.v0, 4));
    leader.x = follower.x + s_eq + leader.len;

    double closest = gap(follower, leader);
    const int steps = std::lround(t_end / dt);
    for (int i = 0; i < steps; i++) {
        double a_leader = i * dt >= sc.t_brake ? -sc.b_hard : 0;
        double a_follower = idm_accel(p, follower.v, gap(follower, leader), follower.v - leader.v);
        step(leader, a_leader, dt);
        step(follower, a_follower, dt);
        closest = std::min(closest, gap(follower, leader));
        if (closest < 0) break; // collided, stop here
    }
    return {closest, closest < 0};
}
