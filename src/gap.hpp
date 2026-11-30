/*
 * The minimum bumper to bumper gap a follower needs behind a leader
 * the worst case is if leader brakes, the follower reacts late (latency)
 * and then needs stopping_distance() to stop.
 *
 * so the gap has to cover that difference, plus some margin

 * we can use the same function for both checks in a lane change
 * just need to pass in ego into leader or follower depending on
 * front vs rear checks.

 * assumes the follower cant brake harder than the leader. if it does, we're
 * overestimating, which is safer.
*/

#pragma once

#include "stopping.hpp"

inline double min_gap(double v_f, double a_f, double tau_f, double b_f,
                      double v_l, double b_l, double margin) {
    return stopping_distance(v_f, a_f, tau_f, b_f) - v_l * v_l / (2 * b_l) + margin;
}
