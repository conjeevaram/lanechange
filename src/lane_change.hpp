/*
 * one lane change, simulated from when ego starts moving sideways
 * ego is stuck behind a slow vehicle. the lane next to it is faster, with a leader ahead of the gap
 * and an idm follower behind it, who reacts to ego once it has reached some threshold into the target lane
 * ego follows the quintic from lateral.hpp sideways, and follows both the leader and the slow vehicle with idm
 * collisions are 2d rectangle overlaps, so lateral motion can cause collision, not just longitudinal gaps
*/

#pragma once

#include "idm.hpp"
#include "lanes.hpp"
#include "lateral.hpp"
#include "vehicles.hpp"
#include "world.hpp"

#include <algorithm>
#include <cmath>

// follower treats ego as its leader once this fraction of ego is in its lane (placeholder)
constexpr double react_fraction = 0.5;

struct LaneChange {
    VehicleSpec ego_spec = truck;
    VehicleSpec slow_spec = truck;
    VehicleSpec leader_spec = car;
    VehicleSpec follower_spec = car;
    double ego_v = 24; // same as the slow vehicle, ego is stuck behind it
    double slow_v = 24;
    double leader_v = 30;
    double follower_v = 30;
    double duration = 6;
    double rollout = 12; // extra time after the lane change, to catch late collisions
    double gap_slow = 50;
    double gap_ahead = 100;
    double gap_behind = 100;
    double ego_tau = 1;                // ego sees the leader brake this long after it starts
    double ego_brake = 4;              // and then brakes this hard
    IdmParams follower{33, 1.5, 1.5, 2, 2};
    double t_brake = 1e9; // when the leader starts braking, default is that it doesnt
    double b_hard = 5;
};

struct Outcome {
    bool hit_leader = false;
    bool hit_follower = false;
    bool hit_slow = false;
    bool crashed() const { return hit_leader || hit_follower || hit_slow; }
};

// accel to follow the vehicle ahead, or to brake flat out if there is no gap left
inline double follow(const IdmParams& p, const Vehicle& me, const Vehicle& ahead) {
    double s = gap(me, ahead);
    return s <= 0 ? -me.b_max : idm_accel(p, me.v, s, me.v - ahead.v);
}

inline Outcome run_lane_change(const LaneChange& lc) {
    const double dt = 0.05;
    const LateralPath path{lane_width, lc.duration};

    Vehicle ego{0, lc.ego_v, lc.ego_spec.len, lc.ego_spec.b_max};
    Vehicle slow{lc.gap_slow + lc.slow_spec.len, lc.slow_v, lc.slow_spec.len, lc.slow_spec.b_max};
    Vehicle leader{lc.gap_ahead + lc.leader_spec.len, lc.leader_v, lc.leader_spec.len, lc.leader_spec.b_max};
    Vehicle follower{-ego.len - lc.gap_behind, lc.follower_v, lc.follower_spec.len, lc.follower_spec.b_max};

    const int steps = std::lround((lc.duration + lc.rollout) / dt);
    for (int i = 0; i <= steps; i++) {
        double t = i * dt;
        // x is the front bumper, so the center is 0.5 a length back
        Corners ego_c = corners(lc.ego_spec, ego.x - ego.len / 2, lat_pos(path, t), heading(path, ego.v, t));
        Outcome hit;
        hit.hit_leader = rects_overlap(ego_c, corners(lc.leader_spec, leader.x - leader.len / 2, lane_width, 0));
        hit.hit_follower = rects_overlap(ego_c, corners(lc.follower_spec, follower.x - follower.len / 2, lane_width, 0));
        hit.hit_slow = rects_overlap(ego_c, corners(lc.slow_spec, slow.x - slow.len / 2, 0, 0));
        if (hit.crashed()) return hit;

        double in_target = target_lane_fraction(ego_c);

        double a_leader = t >= lc.t_brake ? -lc.b_hard : 0;
        double a_follower = follow(lc.follower, follower, leader);
        // only react to ego if it is actually ahead of the follower
        if (in_target >= react_fraction && ego.x > follower.x) a_follower = std::min(a_follower, follow(lc.follower, follower, ego));

        double a_ego = lc.ego_spec.a_max;
        if (leader.x > ego.x) {
            a_ego = std::min(a_ego, follow(ego_idm(lc.ego_spec), ego, leader));
            // idm brakes too late for a hard stop. the gap check counts on this response, so ego has to actually do it
            if (t >= lc.t_brake + lc.ego_tau) a_ego = std::min(a_ego, -lc.ego_brake);
        }
        if (in_target < 1) a_ego = std::min(a_ego, follow(ego_idm(lc.ego_spec), ego, slow)); // still partly behind the slow vehicle

        step(leader, a_leader, dt);
        step(follower, a_follower, dt);
        step(slow, 0, dt);
        step(ego, a_ego, dt);
    }
    return {};
}
