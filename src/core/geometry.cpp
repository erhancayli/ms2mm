// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "geometry.hpp"

#include <algorithm>

namespace ms2mm {

SegmentPoint closest_point_on_segment(Vec2 a, Vec2 b, Vec2 p) {
    const Vec2 ab = b - a;
    const double len2 = norm2(ab);
    if (len2 <= 0.0) {
        return SegmentPoint{a, 0.0};
    }
    const double t = std::clamp(dot(p - a, ab) / len2, 0.0, 1.0);
    return SegmentPoint{a + t * ab, t};
}

double capsule_disc_clearance(Vec2 a, Vec2 b, double capsule_radius, Vec2 centre,
                              double disc_radius) {
    const SegmentPoint c = closest_point_on_segment(a, b, centre);
    return norm(centre - c.point) - capsule_radius - disc_radius;
}

}  // namespace ms2mm
