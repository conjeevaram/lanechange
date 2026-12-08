// lane changes drawn at random
#pragma once

#include "lane_change.hpp"
#include "rng.hpp"

inline LaneChange sample_lane_change(Rng& rng) {
    LaneChange lc;
    lc.ego_v = uniform(rng, 25, 30);
    lc.leader_v = uniform(rng, 20, 28);
    lc.follower_v = uniform(rng, 24, 30);
    lc.duration = uniform(rng, 3, 6);
    lc.gap_ahead = uniform(rng, 0, 100);
    lc.gap_behind = uniform(rng, 0, 100);
    lc.follower.v0 = uniform(rng, 30, 34);
    lc.follower.T = uniform(rng, 1, 2.5);
    lc.follower.a_max = uniform(rng, 1, 2);
    lc.follower.b = uniform(rng, 1.5, 3);
    lc.t_brake = uniform(rng, 0, 8);
    lc.b_hard = uniform(rng, 3, 9);
    lc.rollout = 0;
    return lc;
}
