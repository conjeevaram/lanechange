/*
 * runs n scenarios each with a unique seed, and writes to a csv
*/

#pragma once

#include "scenario.hpp"

#include <algorithm>
#include <cstdio>

struct Summary {
    int collisions;
    double closest_gap;
};

inline Summary run_all(int n, std::FILE* csv) {
    std::fprintf(csv, "seed,v0,T,a_max,b,s0,v_leader,t_brake,b_hard,closest_gap,collided\n");

    Summary summary{0, 1e9};
    for (int seed = 0; seed < n; seed++) {
        Rng rng(seed);
        Scenario sc = sample_scenario(rng);
        Result r = run(sc);
        std::fprintf(csv, "%d,%g,%g,%g,%g,%g,%g,%g,%g,%g,%d\n", seed, sc.follower.v0, sc.follower.T,
                     sc.follower.a_max, sc.follower.b, sc.follower.s0, sc.v_leader, sc.t_brake,
                     sc.b_hard, r.closest_gap, r.collided);
        summary.collisions += r.collided;
        summary.closest_gap = std::min(summary.closest_gap, r.closest_gap);
    }
    return summary;
}
