/*
 * Random number gen for the monte carlo
 * why this exists: reproducability only works if the same seed gives the exact same scenario
 * every time, on any machine. the issue is that the standard does not fix how std::uniform_real_distribution
 * turns raw numbers into a double in [lo, hi), so gcc, clang and msvc can to build different
   scenarios from the same seed - Not good!
 * so we keep the same engine and do the raw bits -> double step here, in the two fns below
*/

#pragma once

#include <random>

using Rng = std::mt19937_64;

// uniform in [0, 1). rng() is a random uint64, but a double only keeps 53 bits of
// precision, so dividing by 2^64 could round up to exactly 1. So instead keep the first 53 bits
// (we can use bitshifting for this) and divide by 2^53, which lands in [0, 1)
inline double uniform01(Rng& rng) {
    return (rng() >> 11) * (1.0 / 9007199254740992.0);
}

// uniform in [lo, hi)
inline double uniform(Rng& rng, double lo, double hi) {
    return lo + (hi - lo) * uniform01(rng);
}
