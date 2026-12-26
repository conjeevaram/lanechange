// every sampled lane change must be a path the vehicle can actually drive
#include "../src/lane_scenario.hpp"

#include <cstdio>

int main() {
    for (int seed = 0; seed < 10000; seed++) {
        Rng rng(seed);
        LaneChange lc = sample_lane_change(rng, classes[seed % 3].spec);
        if (!check_path(LateralPath{lane_width, lc.duration}, lc.ego_v, lc.ego_spec).ok) {
            std::printf("FAIL seed %d: sampled path is not feasible\n", seed);
            return 1;
        }
    }
    std::puts("all clear!");
}
