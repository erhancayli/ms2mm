// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: planar two-joint robot arm seen from above (two revolute joints,
// standard textbook kinematics). Link 0 runs from the base to the elbow and
// link 1 from the elbow to the tool point.
#pragma once

#include "vec2.hpp"

namespace ms2mm {

struct ArmGeometry {
    Vec2 base{0.0, 0.0};
    double l1 = 0.55;           // m, base to elbow
    double l2 = 0.45;           // m, elbow to tool point (tool included)
    double link_radius = 0.06;  // m, capsule radius used for clearance
};

struct JointPos {
    double q1 = 0.0;  // rad, absolute angle of link 0
    double q2 = 0.0;  // rad, angle of link 1 relative to link 0
};

struct JointVel {
    double dq1 = 0.0;  // rad/s
    double dq2 = 0.0;  // rad/s
};

constexpr JointVel operator*(double k, JointVel v) { return JointVel{k * v.dq1, k * v.dq2}; }

struct ArmPose {
    Vec2 base;
    Vec2 elbow;
    Vec2 tool;
};

ArmPose forward_kinematics(const ArmGeometry& g, JointPos q);

// Velocity of the point at fraction t (0..1) along a link.
// link 0: base (t = 0) to elbow (t = 1); link 1: elbow (t = 0) to tool (t = 1).
Vec2 link_point_velocity(const ArmGeometry& g, JointPos q, JointVel dq, int link, double t);

// Highest speed of any point of the arm. Point velocity is affine along each
// link, so the maximum is always at the elbow or at the tool point.
double max_point_speed(const ArmGeometry& g, JointPos q, JointVel dq);

// Inverse kinematics for a tool point target. elbow selects the branch
// (+1 or -1). Returns false if the target is out of reach.
bool inverse_kinematics(const ArmGeometry& g, Vec2 target, int elbow, JointPos& out);

// Wraps an angle to (-pi, pi].
double wrap_angle(double rad);

}  // namespace ms2mm
