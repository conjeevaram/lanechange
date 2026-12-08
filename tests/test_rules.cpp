// R0 goes when both gaps are big enough and waits when either is too small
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
    R0 r;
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

    std::puts("all clear!");
}
