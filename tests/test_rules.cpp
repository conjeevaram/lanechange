// R0 and R1 go when both gaps are big enough and wait when either is too small
#include "../src/rules.hpp"

#include <cstdio>

int main() {
    LaneChange lc;
    lc.gap_ahead = 150;
    lc.gap_behind = 150;
    if (!r0_go(lc)) {
        std::puts("FAIL big gaps on both sides should go");
        return 1;
    }

    lc.gap_ahead = 5;
    if (r0_go(lc)) {
        std::puts("FAIL gap too small ahead should wait");
        return 1;
    }

    lc.gap_ahead = 150;
    lc.gap_behind = 5;
    if (r0_go(lc)) {
        std::puts("FAIL gap too small behind should wait");
        return 1;
    }

    // front threshold: just over the needed gap goes, just under waits
    Assumptions r;
    lc = LaneChange();
    lc.gap_behind = 1000;
    double need = min_gap(lc.ego_v, 0, r.tau, r.b_react, lc.leader_v, r.b_worst, r.margin);
    lc.gap_ahead = need + 0.01;
    bool over = r0_go(lc);
    lc.gap_ahead = need - 0.01;
    bool under = r0_go(lc);
    if (!over || under) {
        std::puts("FAIL front threshold");
        return 1;
    }

    // things ego can't see (when the leader brakes, the follower's driver model) must not change the decision
    lc = LaneChange();
    lc.gap_ahead = 150;
    lc.gap_behind = 150;
    bool before = r0_go(lc);
    lc.t_brake = 0;
    lc.b_hard = 9;
    lc.follower.T = 2.5;
    lc.follower.v0 = 34;
    if (r0_go(lc) != before) {
        std::puts("FAIL decision depends on things ego cannot see");
        return 1;
    }

    // the leader brakes from the start as hard as the rule assumed. R1 knows ego cannot brake during
    // the lane change so nothing it accepts hits the leader, R0 assumes ego reacts after tau and does
    Assumptions a;
    a.b_worst = 3;
    int r0_accepted = 0, r0_crashed = 0, r1_accepted = 0, r1_crashed = 0;
    for (int seed = 0; seed < 20000; seed++) {
        Rng rng(seed);
        lc = sample_lane_change(rng);
        lc.t_brake = 0;
        lc.b_hard = a.b_worst;
        bool go0 = r0_go(lc, a);
        bool go1 = r1_go(lc, a);
        if (go1 && !go0) {
            std::puts("FAIL R1 should only go where R0 goes");
            return 1;
        }
        if (go0) {
            r0_accepted++;
            r0_crashed += run_lane_change(lc).hit_leader;
        }
        if (go1) {
            r1_accepted++;
            r1_crashed += run_lane_change(lc).hit_leader;
        }
    }
    if (r1_accepted == 0 || r0_crashed == 0) {
        std::puts("FAIL check is vacuous, R1 accepted nothing or R0 never crashed");
        return 1;
    }
    if (r1_crashed != 0) {
        std::printf("FAIL R1 accepted %d lane changes and %d hit the leader\n", r1_accepted, r1_crashed);
        return 1;
    }

    std::puts("all clear!");
}
