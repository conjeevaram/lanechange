/*
 * Intelligent Driver Model (IDM) from Treiber, Hennecke, Helbing 2000
 * (https://arxiv.org/pdf/cond-mat/0002177)
 * has been the defacto standard for modelling traffic behaviour for a VERY long time. First
 * learned about it here: https://waymo.com/research/waymax/.

 * some diffs from the paper
   - dynamic term of s_star is clamped at 0, otherwise a leader pulling away fast makes the
     follower brake (squaring it loses the sign)
   - no reaction delay, no noise
 * we also dont clamp braking or velocity, so the world (higher level sim) will have to define this behaviour
*/

#pragma once

#include "vehicles.hpp"

#include <algorithm>
#include <cmath>

struct IdmParams {
    double v0;     // desired speed
    double T;      // desired time headway
    double a_max;  // max accel
    double b;      // comfortable braking
    double s0;     // min standstill gap
};

// how ego follows. the driver is the same for every class, how fast it speeds up isnt
inline IdmParams ego_idm(const VehicleSpec& spec) { return {30, 1.5, spec.a_max, 2, 2}; }

// v: current agent speed, s: bumper gap to leader, dv: closing speed (agent speed - leader speed)
inline double idm_accel(const IdmParams& p, double v, double s, double dv) {
    double dynamic = v * p.T + v * dv / (2 * std::sqrt(p.a_max * p.b));
    double s_star = p.s0 + std::max(0.0, dynamic); // leader pulling away shouldn't shrink it below s0
    return p.a_max * (1 - std::pow(v / p.v0, 4) - (s_star / s) * (s_star / s));
}
