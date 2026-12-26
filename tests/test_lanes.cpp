// SAT on cases worked out by hand, then five lane changes with known outcomes
#include "../src/lane_change.hpp"

#include <cmath>
#include <cstdio>

int main() {
    // a 2 x 2 square turned 45 degrees is a diamond whose tips are 1.414 from its center
    const VehicleSpec square{2, 2, 1, 1, 1, 1, 1};
    const double quarter = std::atan(1.0);
    Corners diamond = corners(square, 0, 0, quarter);

    // doesnt touch tip or edge
    Corners near_corner = corners(square, 2.2, 2.2, 0);
    // left edge at 0.5 is inside the right tip at 1.414
    Corners across_tip = corners(square, 1.5, 0, 0);
    // left edge at 2 is past right tip
    Corners past_tip = corners(square, 3, 0, 0);

    if (rects_overlap(diamond, near_corner) || rects_overlap(near_corner, diamond)) {
        std::puts("FAIL diamond and square near its corner are apart");
        return 1;
    }
    if (!rects_overlap(diamond, across_tip) || !rects_overlap(across_tip, diamond)) {
        std::puts("FAIL diamond tip reaches the square");
        return 1;
    }
    if (rects_overlap(diamond, past_tip) || rects_overlap(past_tip, diamond)) {
        std::puts("FAIL square is past the diamond tip");
        return 1;
    }

    // ego starts alongside a faster follower, so the follower collides from behind
    LaneChange lc;
    lc.gap_behind = 0;
    if (!run_lane_change(lc).hit_follower) {
        std::puts("FAIL follower should hit ego");
        return 1;
    }

    // almost no room behind a leader that brakes hard, so ego hits it even though it is braking too
    lc = LaneChange();
    lc.gap_ahead = 6;
    lc.leader_v = 24;
    lc.duration = 5;
    lc.t_brake = 0;
    lc.b_hard = 9;
    if (!run_lane_change(lc).hit_leader) {
        std::puts("FAIL ego should hit leader");
        return 1;
    }

    // a leader far slower than ego, ego has to brake for it
    lc = LaneChange();
    lc.gap_ahead = 60;
    lc.leader_v = 15;
    if (run_lane_change(lc).crashed()) {
        std::puts("FAIL ego should brake for the leader");
        return 1;
    }

    // the slow vehicle stops while ego is still behind it, there is room to brake but not to ignore it
    lc = LaneChange();
    lc.slow_v = 5;
    if (run_lane_change(lc).crashed()) {
        std::puts("FAIL ego should brake for the slow vehicle");
        return 1;
    }

    // a faster follower has to brake once ego is in its lane, and does in time (IDM)
    lc = LaneChange();
    lc.gap_behind = 45;
    if (run_lane_change(lc).crashed()) {
        std::puts("FAIL follower should have braked in time");
        return 1;
    }

    std::puts("all clear!");
}
