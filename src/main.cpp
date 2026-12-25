/*
 * runs the gap check over sampled lane changes and prints how often it goes and how often it crashes
 * more to come - vehicle classes, calibrated drivers etc.
*/

#include "rules.hpp"

#include <cstdio>

int main() {
    const int n = 100000;
    RuleSummary always = run_rule(n, [](const LaneChange&) { return true; });
    std::printf("no gap check: crashed %d of %d (%d hit the leader, %d hit the follower)\n", always.crashed, n, always.hit_leader, always.hit_follower);

    // how hard the leader is assumed able to brake sets how many lane changes the gap check takes
    for (double b_worst : {3.0, 4.5, 6.0, 7.5, 9.0}) {
        Assumptions r;
        r.b_worst = b_worst;
        RuleSummary s = run_rule(n, [&](const LaneChange& lc) { return gap_check(lc, r); });
        std::printf("b_worst %.1f  went %6d, crashed %4d\n", b_worst, s.went, s.crashed);
    }
}
