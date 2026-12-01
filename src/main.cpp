/*
 * runs the monte carlo and prints a one liner - the actual loop lives in runner.hpp
 * more to come - vehicle classes, calibrated drivers etc.
*/

#include "runner.hpp"

#include <cstdio>

int main() {
    const int n = 100000;
    std::FILE* csv = std::fopen("results.csv", "w");
    Summary s = run_all(n, csv);
    std::fclose(csv);
    std::printf("%d scenarios, %d collisions, closest gap seen %.2f m\n", n, s.collisions, s.closest_gap);
}
