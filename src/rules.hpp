/*
 * the gap check decides before the lane change starts whether to go or wait. it only sees speeds and the two
 * gaps, not when the leader will brake or how the follower drives
 *
 * go if both gaps cover the worst case from gap.hpp:
 * front: the leader brakes as hard as a car can, ego reacts after tau and brakes at b_react
 * rear: ego brakes as hard as it can, the follower reacts after tau and brakes at b_react
 * how hard the leader can brake is a guess, how hard ego can brake is not, it comes from its vehicle class
*/

#pragma once

#include "gap.hpp"
#include "lane_scenario.hpp"

// all placeholders
struct Assumptions {
    double tau = 1;              // reaction time of whoever has to brake
    double b_react = 4;          // how hard they brake
    double b_leader = car.b_max; // hardest the leader can brake
    double margin = 1;           // extra bumper gap
};

inline bool gap_check(const LaneChange& lc, const Assumptions& a = Assumptions{}) {
    bool front = lc.gap_ahead >= min_gap(lc.ego_v, 0, a.tau, a.b_react, lc.leader_v, a.b_leader, a.margin);
    bool rear = lc.gap_behind >= min_gap(lc.follower_v, 0, a.tau, a.b_react, lc.ego_v, lc.ego_spec.b_max, a.margin);
    return front && rear;
}

struct RuleSummary {
    int went = 0;
    int hit_leader = 0;
    int hit_follower = 0;
    int hit_slow = 0;
};

// run a rule over the same sampled lane changes, ego only goes when the rule says so
template <class Rule>
inline RuleSummary run_rule(int n, const VehicleSpec& ego, Rule go) {
    RuleSummary s;
    for (int seed = 0; seed < n; seed++) {
        Rng rng(seed);
        LaneChange lc = sample_lane_change(rng, ego);
        if (!go(lc)) continue;
        Outcome o = run_lane_change(lc);
        s.went++;
        s.hit_leader += o.hit_leader;
        s.hit_follower += o.hit_follower;
        s.hit_slow += o.hit_slow;
    }
    return s;
}
