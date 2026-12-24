/*
 * rules decide before the lane change starts whether to go or wait. they only see speeds and the two
 * gaps, not when the leader will brake or how the follower drives
 *
 * go if both gaps cover the worst case from gap.hpp: the car in front brakes at b_worst, the car
 * behind reacts after tau and then brakes at b_react. in the front check ego is the one reacting,
 * in the rear check the follower is
 *
 * R0 lets ego react after tau. R1 knows ego holds speed until the lane change is over, so ego
 * cannot start braking before then
*/

#pragma once

#include "gap.hpp"
#include "lane_scenario.hpp"

#include <algorithm>

// all placeholders
struct Assumptions {
    double tau = 1;      // reaction time of whoever has to brake
    double b_react = 4;  // how hard they brake
    double b_worst = 9;  // how hard the car in front is assumed able to brake
    double margin = 1;   // extra bumper gap
};

inline bool r0_go(const LaneChange& lc, const Assumptions& r = Assumptions{}) {
    bool front = lc.gap_ahead >= min_gap(lc.ego_v, 0, r.tau, r.b_react, lc.leader_v, r.b_worst, r.margin);
    bool rear = lc.gap_behind >= min_gap(lc.follower_v, 0, r.tau, r.b_react, lc.ego_v, r.b_worst, r.margin);
    return front && rear;
}

inline bool r1_go(const LaneChange& lc, const Assumptions& r = Assumptions{}) {
    double tau_ego = std::max(r.tau, lc.duration);
    bool front = lc.gap_ahead >= min_gap(lc.ego_v, 0, tau_ego, r.b_react, lc.leader_v, r.b_worst, r.margin);
    bool rear = lc.gap_behind >= min_gap(lc.follower_v, 0, r.tau, r.b_react, lc.ego_v, r.b_worst, r.margin);
    return front && rear;
}

struct RuleSummary {
    int went = 0;
    int crashed = 0;
    int hit_leader = 0;
    int hit_follower = 0;
};

// run a rule over the same sampled lane changes, ego only goes when the rule says so
template <class Rule>
inline RuleSummary run_rule(int n, Rule go) {
    RuleSummary s;
    for (int seed = 0; seed < n; seed++) {
        Rng rng(seed);
        LaneChange lc = sample_lane_change(rng);
        if (!go(lc)) continue;
        Outcome o = run_lane_change(lc);
        s.went++;
        s.crashed += o.hit_leader || o.hit_follower;
        s.hit_leader += o.hit_leader;
        s.hit_follower += o.hit_follower;
    }
    return s;
}
