/*
 * lateral traj of a lane change, with a kinematic feasibility check using KINEMATIC bicycle model
 * we define zero lateral speed and zero lateral acceleration at both ends
*/

#pragma once

#include "vehicles.hpp"

#include <algorithm>
#include <cmath>

struct LateralPath {
    double width; // total lateral dist to move
    double duration;
};

// progress through the maneuver from 0 to 1
inline double progress(const LateralPath& p, double t) {
    return std::clamp(t / p.duration, 0.0, 1.0);
}

inline double lat_pos(const LateralPath& p, double t) {
    double u = progress(p, t);
    return p.width * u * u * u * (10 - 15 * u + 6 * u * u); // analytically derived from the endpoint constraints - see the (future) writeup for the derivation
}

inline double lat_vel(const LateralPath& p, double t) {
    double u = progress(p, t);
    return 30 * p.width * u * u * (1 - u) * (1 - u) / p.duration; // first deriv of the above
}

inline double lat_acc(const LateralPath& p, double t) {
    double u = progress(p, t);
    return 60 * p.width * u * (1 - u) * (1 - 2 * u) / (p.duration * p.duration); // second deriv
}

// largest lateral accel magnitude along the path, derived analytically
// this is used for validating against the vehicle constraints
inline double peak_lat_acc(const LateralPath& p) {
    return 10 / std::sqrt(3.0) * std::fabs(p.width) / (p.duration * p.duration);
}

// angle between the vehicle body and the lane direction
inline double heading(const LateralPath& p, double v, double t) {
    if (v < 1) return 0; // near zero speed any lateral velocity makes atan2 turn ego sideways
    return std::atan2(lat_vel(p, t), v);
}

inline double curvature(const LateralPath& p, double v, double t) {
    double vy = lat_vel(p, t);
    return v * lat_acc(p, t) / std::pow(v * v + vy * vy, 1.5);
}

inline double steer_angle(const LateralPath& p, double v, double t, const VehicleSpec& spec) {
    return std::atan(spec.wheelbase * curvature(p, v, t));
}

struct PathCheck {
    double peak_heading;
    double peak_steer;
    bool ok;
};

inline PathCheck check_path(const LateralPath& p, double v, const VehicleSpec& spec) {
    PathCheck c{0, 0, false};
    if (v <= 0) return c; // if the vehicle isnt moving forward its infeasible
    const int n = 1000;
    for (int i = 0; i <= n; i++) {
        double t = p.duration * i / n;
        c.peak_heading = std::max(c.peak_heading, std::fabs(heading(p, v, t)));
        c.peak_steer = std::max(c.peak_steer, std::fabs(steer_angle(p, v, t, spec)));
    }
    c.ok = c.peak_steer <= spec.max_steer && peak_lat_acc(p) <= spec.max_lat_acc;
    return c;
}
