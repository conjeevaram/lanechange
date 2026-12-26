/*
 * runs the gap check over the same sampled lane changes for each vehicle class, and prints how often it goes and what it hits
*/

#include "rules.hpp"

#include <cstdio>

void print(const char* name, const RuleSummary& s) {
    std::printf("  %-13s went %6d, hit leader %5d, follower %5d, slow vehicle %5d\n", name, s.went, s.hit_leader, s.hit_follower, s.hit_slow);
}

int main() {
    const int n = 100000;
    for (const VehicleClass& ego : classes) {
        std::printf("ego is a %s\n", ego.name);
        print("no gap check", run_rule(n, ego.spec, [](const LaneChange&) { return true; }));
        print("gap check", run_rule(n, ego.spec, [](const LaneChange& lc) { return gap_check(lc); }));
    }
}
