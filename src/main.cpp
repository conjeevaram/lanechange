/*
 * runs each rule over the same sampled lane changes and prints how often it goes and how often it crashes
 * more to come - vehicle classes, calibrated drivers etc.
*/

#include "rules.hpp"

#include <cstdio>

int main() {
    const int n = 100000;
    RuleSummary always = run_rule(n, [](const LaneChange&) { return true; });
    std::printf("no gap check: went on %d of %d, %d hit the leader, %d hit the follower\n", always.went, n, always.hit_leader, always.hit_follower);

    RuleSummary r0 = run_rule(n, [](const LaneChange& lc) { return r0_go(lc); });
    std::printf("R0: went on %d of %d, %d hit the leader, %d hit the follower\n", r0.went, n, r0.hit_leader, r0.hit_follower);
}
