// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "arm.hpp"

#include <algorithm>
#include <cmath>

namespace ms2mm {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

ArmPose forward_kinematics(const ArmGeometry& g, JointPos q) {
    ArmPose p;
    p.base = g.base;
    p.elbow = g.base + g.l1 * unit_from_angle(q.q1);
    p.tool = p.elbow + g.l2 * unit_from_angle(q.q1 + q.q2);
    return p;
}

Vec2 link_point_velocity(const ArmGeometry& g, JointPos q, JointVel dq, int link, double t) {
    // d/dt of l * (cos a, sin a) is l * da/dt * (-sin a, cos a).
    const Vec2 elbow_vel = (g.l1 * dq.dq1) * perp(unit_from_angle(q.q1));
    if (link == 0) {
        return t * elbow_vel;
    }
    const Vec2 rel_vel = (t * g.l2 * (dq.dq1 + dq.dq2)) * perp(unit_from_angle(q.q1 + q.q2));
    return elbow_vel + rel_vel;
}

double max_point_speed(const ArmGeometry& g, JointPos q, JointVel dq) {
    const double elbow = norm(link_point_velocity(g, q, dq, 0, 1.0));
    const double tool = norm(link_point_velocity(g, q, dq, 1, 1.0));
    return std::max(elbow, tool);
}

bool inverse_kinematics(const ArmGeometry& g, Vec2 target, int elbow, JointPos& out) {
    const Vec2 p = target - g.base;
    const double r2 = norm2(p);
    const double c2 = (r2 - g.l1 * g.l1 - g.l2 * g.l2) / (2.0 * g.l1 * g.l2);
    constexpr double kSlack = 1e-12;
    if (c2 < -1.0 - kSlack || c2 > 1.0 + kSlack) {
        return false;
    }
    const double c = std::clamp(c2, -1.0, 1.0);
    const double s = (elbow >= 0 ? 1.0 : -1.0) * std::sqrt(std::max(0.0, 1.0 - c * c));
    out.q2 = std::atan2(s, c);
    out.q1 = std::atan2(p.y, p.x) - std::atan2(g.l2 * s, g.l1 + g.l2 * c);
    out.q1 = wrap_angle(out.q1);
    return true;
}

double wrap_angle(double rad) {
    double a = std::fmod(rad + kPi, 2.0 * kPi);
    if (a <= 0.0) {
        a += 2.0 * kPi;
    }
    return a - kPi;
}

}  // namespace ms2mm
