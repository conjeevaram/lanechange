/*
 * world is the sim - defines vehicle state and behaviour
 * drivers (idm) make decisions on what accel they want, step() applies it within some
   limits, and gap() measures how close two vehicles are
 * for now this is one lane (1d), and we define pos (x) as the front bumper position
 * gap = leader rear bumper - followers front bumper
*/
#pragma once

#include <algorithm>

struct Vehicle {
    double x;      // front bumper position
    double v;      // speed
    double len;    // length
    double b_max;  // hardest braking this vehicle can do (positive number), m/s^2
};

// advance one vehicle by dt with the commanded accel a
inline void step(Vehicle& agent, double a, double dt) {
    a = std::max(a, -agent.b_max);
    double v_before = agent.v;
    agent.v = std::max(0.0, agent.v + a * dt); // never drive backwards
    agent.x += 0.5 * (v_before + agent.v) * dt; // average speed over the step
}

inline double gap(const Vehicle& follower, const Vehicle& leader) {
    return leader.x - leader.len - follower.x;
}
