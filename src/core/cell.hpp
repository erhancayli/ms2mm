// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: turns robot state + person position into the per-point
// observations the guardian needs (clearance and directed speeds).
//
// Candidate points per link: the point closest to the person and the link's
// outer end (elbow, tool). The closest point has the smallest clearance; the
// outer end usually moves fastest. The guardian takes the worst case.
#pragma once

#include <array>

#include "arm.hpp"
#include "guard_logic.hpp"
#include "vec2.hpp"

namespace ms2mm {

struct CellObservation {
    std::array<PointObservation, 4> points{};
    int n_points = 0;
    double v_max_actual = 0.0;
    double v_max_nominal = 0.0;
    double min_clearance_m = 0.0;
};

// q: joint positions; dq_actual: actual joint velocities; dq_nominal: joint
// velocities at 100 % speed override (where the robot is heading).
CellObservation observe(const ArmGeometry& g, JointPos q, JointVel dq_actual, JointVel dq_nominal,
                        Vec2 person, double person_radius);

// Smallest clearance between the arm (both capsules) and the person disc.
double arm_person_clearance(const ArmGeometry& g, JointPos q, Vec2 person, double person_radius);

// Builds the guardian input for an observation.
GuardInput make_guard_input(const CellObservation& obs, std::int64_t now_ns, bool budget_ok,
                            bool person_present);

}  // namespace ms2mm
