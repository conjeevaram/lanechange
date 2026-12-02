/*
 * vehicle geometry in the lanes: collision checking, bounding boxes, calculating how far into the lane ego is
 * y is the lateral position of the vehicle center,(from middle of ego lane, positive towards target lane)
 * collision detection uses SAT: two rectangles are apart if on some edge direction their projections dont overlap
*/

#pragma once

#include "vehicles.hpp"

#include <algorithm>
#include <array>
#include <cmath>

constexpr double lane_width = 3.7; // placeholder

struct Vec2d {
    double x, y;
};

inline double dot(Vec2d a, Vec2d b) {
    return a.x * b.x + a.y * b.y;
}

using Corners = std::array<Vec2d, 4>;

// the four corners of a len x width rectangle centered at (cx, cy), rotated by heading
inline Corners corners(const VehicleSpec& spec, double cx, double cy, double heading) {
    Vec2d along{std::cos(heading), std::sin(heading)};
    Vec2d across{-std::sin(heading), std::cos(heading)};
    double a = spec.len / 2, b = spec.width / 2;
    Corners c;
    int i = 0;
    for (double sa : {-1.0, 1.0}) {
        for (double sb : {-1.0, 1.0}) {
            c[i++] = {cx + sa * a * along.x + sb * b * across.x, cy + sa * a * along.y + sb * b * across.y};
        }
    }
    return c;
}

// shadow of the corners on an axis, as [lo, hi]
inline std::array<double, 2> shadow(const Corners& c, Vec2d axis) {
    double lo = dot(c[0], axis), hi = lo;
    for (Vec2d p : c) {
        lo = std::min(lo, dot(p, axis));
        hi = std::max(hi, dot(p, axis));
    }
    return {lo, hi};
}

// overlap iff the shadows overlap on every edge direction of both rectangles
inline bool rects_overlap(const Corners& A, const Corners& B) {
    for (const Corners* r : {&A, &B}) {
        Vec2d e1{(*r)[2].x - (*r)[0].x, (*r)[2].y - (*r)[0].y}; // two adjacent edges of this rectangle
        Vec2d e2{(*r)[1].x - (*r)[0].x, (*r)[1].y - (*r)[0].y};
        for (Vec2d axis : {e1, e2}) {
            auto a = shadow(A, axis), b = shadow(B, axis);
            if (a[1] <= b[0] || b[1] <= a[0]) return false;
        }
    }
    return true;
}

// fraction of the vehicle's lateral extent that is inside the target lane, from 0 to 1
inline double target_lane_fraction(const Corners& c) {
    auto y = shadow(c, {0, 1});
    return std::clamp((y[1] - lane_width / 2) / (y[1] - y[0]), 0.0, 1.0);
}
