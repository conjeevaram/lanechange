// the gap check goes when both gaps are big enough and waits when either is too small
#include "../src/rules.hpp"

#include <cstdio>

int main() {
    LaneChange lc;
    lc.gap_ahead = 150;
    lc.gap_behind = 150;
    if (!gap_check(lc)) {
        std::puts("FAIL big gaps on both sides should go");
        return 1;
    }

    lc.gap_ahead = 5;
    if (gap_check(lc)) {
        std::puts("FAIL gap too small ahead should wait");
        return 1;
    }

    lc.gap_ahead = 150;
    lc.gap_behind = 5;
    if (gap_check(lc)) {
        std::puts("FAIL gap too small behind should wait");
        return 1;
    }

    // front threshold: just over the needed gap goes, just under waits
    Assumptions r;
    lc = LaneChange();
    lc.gap_behind = 1000;
    double need = min_gap(lc.ego_v, 0, r.tau, r.b_react, lc.leader_v, r.b_leader, r.margin);
    lc.gap_ahead = need + 0.01;
    bool over = gap_check(lc);
    lc.gap_ahead = need - 0.01;
    bool under = gap_check(lc);
    if (!over || under) {
        std::puts("FAIL front threshold");
        return 1;
    }

    // things ego can't see (when the leader brakes, the follower's driver model) must not change the decision
    lc = LaneChange();
    lc.gap_ahead = 150;
    lc.gap_behind = 150;
    bool before = gap_check(lc);
    lc.t_brake = 0;
    lc.b_hard = 9;
    lc.follower.T = 2.5;
    lc.follower.v0 = 34;
    if (gap_check(lc) != before) {
        std::puts("FAIL decision depends on things ego cannot see");
        return 1;
    }

    // the leader brakes from the start as hard as the check assumed, so nothing it accepts should crash
    int accepted = 0;
    for (int seed = 0; seed < 20000; seed++) {
        Rng rng(seed);
        lc = sample_lane_change(rng, classes[seed % 3].spec);
        lc.t_brake = 0;
        lc.b_hard = r.b_leader;
        if (!gap_check(lc, r)) continue;
        accepted++;
        Outcome o = run_lane_change(lc);
        if (o.crashed()) {
            std::printf("FAIL seed %d: accepted a lane change that crashed\n", seed);
            return 1;
        }
    }
    if (accepted == 0) {
        std::puts("FAIL check is vacuous, nothing was accepted");
        return 1;
    }

    std::puts("all clear!");
}
