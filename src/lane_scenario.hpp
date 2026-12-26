// lane changes drawn at random
#pragma once

#include "lane_change.hpp"
#include "rng.hpp"

// all ranges are placeholders
inline LaneChange sample_lane_change(Rng& rng, const VehicleSpec& ego = truck) {
    LaneChange lc;
    lc.ego_spec = ego;
    lc.slow_v = uniform(rng, 22, 26);
    lc.ego_v = lc.slow_v;
    lc.leader_v = uniform(rng, 28, 33);
    lc.follower_v = uniform(rng, 28, 33);
    lc.duration = uniform(rng, 5, 8);
    lc.gap_slow = uniform(rng, 30, 70);
    lc.gap_ahead = uniform(rng, 0, 200);
    lc.gap_behind = uniform(rng, 0, 200);
    lc.follower.v0 = uniform(rng, 31, 35);
    lc.follower.T = uniform(rng, 1, 2.5);
    lc.follower.a_max = uniform(rng, 1, 2);
    lc.follower.b = uniform(rng, 1.5, 3);
    lc.t_brake = uniform(rng, 0, 15);
    lc.b_hard = uniform(rng, 3, 9);
    return lc;
}
