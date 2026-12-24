/*
 * lane change into a gap, simulated from when ego starts moving sideways
 * ego follows the quintic from lateral.hpp at constant speed, then follows the leader with idm once the lane change is over
 * the target lane has a leader ahead and an idm follower behind, who reacts to ego once it has reached some threshold into the target lane
 * collisions are 2d rectangle overlaps, so lateral motion can cause collision, not just longitudinal gaps
*/

#pragma once

#include "idm.hpp"
#include "lanes.hpp"
#include "lateral.hpp"
#include "vehicles.hpp"
#include "world.hpp"

#include <cmath>

// follower treats ego as its leader once this fraction of ego is in its lane (placeholder)
constexpr double react_fraction = 0.5;

struct LaneChange {
    VehicleSpec ego_spec = car;
    VehicleSpec leader_spec = car;
    VehicleSpec follower_spec = car;
    double ego_v = 28;
    double leader_v = 28;
    double follower_v = 30;
    double duration = 4;
    double rollout = 10; // extra time after the lane change, to catch late collisions
    double gap_ahead = 100;
    double gap_behind = 40;
    IdmParams follower{33, 1.5, 1.5, 2, 2};
    IdmParams ego_idm{33, 1.5, 1.5, 2, 2}; // how ego follows the leader once the lane change is over
    double t_brake = 1e9; // when the leader starts braking, default is that it doesnt
    double b_hard = 5;
};

struct Outcome {
    bool hit_leader;
    bool hit_follower;
};

inline Outcome run_lane_change(const LaneChange& lc) {
    const double dt = 0.05;
    const LateralPath path{lane_width, lc.duration};

    Vehicle ego{0, lc.ego_v, lc.ego_spec.len, lc.ego_spec.b_max};
    Vehicle leader{lc.gap_ahead + lc.leader_spec.len, lc.leader_v, lc.leader_spec.len, lc.leader_spec.b_max};
    Vehicle follower{-ego.len - lc.gap_behind, lc.follower_v, lc.follower_spec.len, lc.follower_spec.b_max};

    const int steps = std::lround((lc.duration + lc.rollout) / dt);
    for (int i = 0; i <= steps; i++) {
        double t = i * dt;
        double y = lat_pos(path, t);
        // x is the front bumper, so the center is 0.5 a length back
        Corners ego_c = corners(lc.ego_spec, ego.x - ego.len / 2, y, heading(path, ego.v, t));
        Outcome hit{rects_overlap(ego_c, corners(lc.leader_spec, leader.x - leader.len / 2, lane_width, 0)),
                    rects_overlap(ego_c, corners(lc.follower_spec, follower.x - follower.len / 2, lane_width, 0))};
        if (hit.hit_leader || hit.hit_follower) return hit;

        double s = gap(follower, leader);
        double dv = follower.v - leader.v;
        // only react to ego if it is actually ahead of the follower
        if (target_lane_fraction(ego_c) >= react_fraction && ego.x > follower.x && gap(follower, ego) < s) {
            s = gap(follower, ego);
            dv = follower.v - ego.v;
        }
        double a_follower = s <= 0 ? -follower.b_max : idm_accel(lc.follower, follower.v, s, dv);
        double a_leader = t >= lc.t_brake ? -lc.b_hard : 0;
        step(leader, a_leader, dt);
        step(follower, a_follower, dt);
        // ego holds speed during the lane change, then follows the leader unless it has already passed it
        double a_ego = 0;
        if (t >= lc.duration && leader.x > ego.x) {
            double s_ego = gap(ego, leader);
            a_ego = s_ego <= 0 ? -ego.b_max : idm_accel(lc.ego_idm, ego.v, s_ego, ego.v - leader.v);
        }
        step(ego, a_ego, dt);
    }
    return {false, false};
}
