/*
 * runs the monte carlo and prints a one liner - the actual loop lives in runner.hpp
 * more to come - vehicle classes, calibrated drivers etc.
*/

#include "rules.hpp"
#include "runner.hpp"

#include <cstdio>

int main() {
    const int n = 100000;
    std::FILE* csv = std::fopen("results.csv", "w");
    Summary s = run_all(n, csv);
    std::fclose(csv);
    std::printf("%d scenarios, %d collisions, closest gap seen %.2f m\n", n, s.collisions, s.closest_gap);

    const int m = 100000;
    RuleSummary always = run_rule(m, [](const LaneChange&) { return true; });
    std::printf("no gap check: went on %d of %d, %d hit the leader, %d hit the follower\n", always.went, m, always.hit_leader, always.hit_follower);

    RuleSummary r0 = run_rule(m, [](const LaneChange& lc) { return r0_go(lc); });
    std::printf("R0: went on %d of %d, %d hit the leader, %d hit the follower\n", r0.went, m, r0.hit_leader, r0.hit_follower);
}
