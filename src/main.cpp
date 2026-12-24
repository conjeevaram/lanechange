/*
 * runs each rule over the same sampled lane changes and prints how often it goes and how often it crashes
 * more to come - vehicle classes, calibrated drivers etc.
*/

#include "rules.hpp"

#include <cstdio>

int main() {
    const int n = 100000;
    RuleSummary always = run_rule(n, [](const LaneChange&) { return true; });
    std::printf("no gap check: crashed %d of %d (%d hit the leader, %d hit the follower)\n", always.crashed, n, always.hit_leader, always.hit_follower);

    // how hard the leader is assumed able to brake sets how many lane changes each rule takes and how many of them crash
    for (double b_worst : {3.0, 4.5, 6.0, 7.5, 9.0}) {
        Assumptions r;
        r.b_worst = b_worst;
        RuleSummary r0 = run_rule(n, [&](const LaneChange& lc) { return r0_go(lc, r); });
        RuleSummary r1 = run_rule(n, [&](const LaneChange& lc) { return r1_go(lc, r); });
        std::printf("b_worst %.1f  R0: went %6d, crashed %4d  R1: went %6d, crashed %4d\n", b_worst, r0.went, r0.crashed, r1.went, r1.crashed);
    }
}
