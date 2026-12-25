// SAT on cases worked out by hand, then five lane changes with known oitcomes
#include "../src/lane_change.hpp"

#include <cmath>
#include <cstdio>

int main() {
    // a 2 x 2 square turned 45 degrees is a diamond whose tips are 1.414 from its center
    const VehicleSpec square{2, 2, 1, 1, 1, 1};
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

    // almost no room behind a slower leader that brakes hard, so ego hits it even though it is braking too
    lc = LaneChange();
    lc.gap_ahead = 6;
    lc.leader_v = 20;
    lc.duration = 3;
    lc.t_brake = 0;
    lc.b_hard = 9;
    if (!run_lane_change(lc).hit_leader) {
        std::puts("FAIL ego should hit leader");
        return 1;
    }

    // ego starts right beside a slower leader and pulls ahead of it before reaching its lane
    lc = LaneChange();
    lc.gap_ahead = -5;
    lc.leader_v = 20;
    Outcome o = run_lane_change(lc);
    if (o.hit_leader || o.hit_follower) {
        std::puts("FAIL ego beside the leader counted as contact");
        return 1;
    }

    // a much faster follower has to brake once ego is in its lane, and does in time (IDM)
    lc = LaneChange();
    lc.follower_v = 33;
    lc.gap_behind = 12;
    o = run_lane_change(lc);
    if (o.hit_leader || o.hit_follower) {
        std::puts("FAIL follower should have braked in time");
        return 1;
    }

    // ego has to brake for a slow leader, holding speed would hit it
    lc = LaneChange();
    lc.gap_ahead = 40;
    lc.leader_v = 20;
    o = run_lane_change(lc);
    if (o.hit_leader) {
        std::puts("FAIL ego should brake for the leader");
        return 1;
    }

    std::puts("all clear!");
}
