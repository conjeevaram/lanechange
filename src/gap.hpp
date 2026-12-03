/*
 * The minimum bumper to bumper gap a follower needs behind a leader
 * the worst case is if leader brakes, the follower reacts late (latency)
 * and then brakes at b_f.
 *
 * closure(t) = how much closer the follower gets than at t = 0. the gap has to
 * cover its max over all t, plus some margin. if the follower brakes harder than
 * the leader, the max is while braking
 *
 * we can use the same function for both checks in a lane change
 * just need to pass in ego into leader or follower depending on
 * front vs rear checks.
*/

#pragma once

#include <algorithm>

// distance covered t seconds into braking at b from speed v
inline double dist_braking(double v, double b, double t) {
    if (t >= v / b) return v * v / (2 * b);
    return v * t - 0.5 * b * t * t;
}

// distance covered t seconds after the follower decides to stop (latency, then braking)
inline double dist_follower(double v, double a, double tau, double b, double t) {
    double v_after = v + a * tau;
    if (a < 0 && v_after <= 0) return dist_braking(v, -a, t); // stops during latency
    if (t <= tau) return v * t + 0.5 * a * t * t;
    return v * tau + 0.5 * a * tau * tau + dist_braking(v_after, b, t - tau);
}

inline double min_gap(double v_f, double a_f, double tau_f, double b_f,
                      double v_l, double b_l, double margin) {
    auto closure = [&](double t) {
        return dist_follower(v_f, a_f, tau_f, b_f, t) - dist_braking(v_l, b_l, t);
    };

    double v_after = v_f + a_f * tau_f;
    bool stops_in_latency = a_f < 0 && v_after <= 0;
    double t_latency_end = stops_in_latency ? -v_f / a_f : tau_f;
    double t_f_stop = stops_in_latency ? t_latency_end : tau_f + v_after / b_f;
    double t_l_stop = v_l / b_l;

    // the closest points are A) when a phase ends (delay over, vehicles stoppoed) or when both speeds match
    double worst = 0;
    for (double t : {t_latency_end, t_f_stop, t_l_stop}) worst = std::max(worst, closure(t));

    if (a_f + b_l < 0) { // speeds match during latency
        double t = (v_l - v_f) / (a_f + b_l);
        if (t > 0 && t < std::min(t_latency_end, t_l_stop)) worst = std::max(worst, closure(t));
    }
    if (!stops_in_latency && b_f > b_l && t_l_stop > tau_f) { // speeds match during braking
        double t = tau_f + (v_after - (v_l - b_l * tau_f)) / (b_f - b_l);
        if (t > tau_f && t < std::min(t_f_stop, t_l_stop)) worst = std::max(worst, closure(t));
    }
    return worst + margin;
}
