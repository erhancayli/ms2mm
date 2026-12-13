// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: distance queries between the robot links and the person.
// Robot links are modelled as capsules (a segment inflated by a radius) and
// the person as a disc seen from above.
#pragma once

#include "vec2.hpp"

namespace ms2mm {

struct SegmentPoint {
    Vec2 point;
    double t = 0.0;  // position along the segment: 0 at a, 1 at b
};

// Closest point to p on the segment a-b. A zero-length segment returns a.
SegmentPoint closest_point_on_segment(Vec2 a, Vec2 b, Vec2 p);

// Signed clearance between a capsule (segment a-b with radius capsule_radius)
// and a disc (centre, disc_radius). Negative values mean the shapes overlap.
double capsule_disc_clearance(Vec2 a, Vec2 b, double capsule_radius, Vec2 centre,
                              double disc_radius);

}  // namespace ms2mm
