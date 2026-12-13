// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "cell.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "geometry.hpp"

namespace ms2mm {

namespace {

PointObservation evaluate_point(const ArmGeometry& g, JointPos q, JointVel dq_actual,
                                JointVel dq_nominal, int link, double t, Vec2 point, Vec2 person,
                                double person_radius) {
    PointObservation o;
    o.link = link;
    o.t = t;
    const Vec2 to_person = person - point;
    const double dist = norm(to_person);
    o.clearance_m = dist - g.link_radius - person_radius;
    const Vec2 va = link_point_velocity(g, q, dq_actual, link, t);
    const Vec2 vn = link_point_velocity(g, q, dq_nominal, link, t);
    if (dist > 1e-9) {
        const Vec2 u = (1.0 / dist) * to_person;
        o.v_dir_actual = std::max(0.0, dot(va, u));
        o.v_dir_nominal = std::max(0.0, dot(vn, u));
    } else {
        // No defined direction: use the full speed (conservative).
        o.v_dir_actual = norm(va);
        o.v_dir_nominal = norm(vn);
    }
    return o;
}

}  // namespace

CellObservation observe(const ArmGeometry& g, JointPos q, JointVel dq_actual, JointVel dq_nominal,
                        Vec2 person, double person_radius) {
    CellObservation obs;
    const ArmPose pose = forward_kinematics(g, q);
    const Vec2 starts[2] = {pose.base, pose.elbow};
    const Vec2 ends[2] = {pose.elbow, pose.tool};
    obs.min_clearance_m = std::numeric_limits<double>::infinity();
    for (int link = 0; link < 2; ++link) {
        const SegmentPoint c = closest_point_on_segment(starts[link], ends[link], person);
        const PointObservation near = evaluate_point(g, q, dq_actual, dq_nominal, link, c.t,
                                                     c.point, person, person_radius);
        const PointObservation tip = evaluate_point(g, q, dq_actual, dq_nominal, link, 1.0,
                                                    ends[link], person, person_radius);
        obs.points[static_cast<std::size_t>(obs.n_points++)] = near;
        obs.points[static_cast<std::size_t>(obs.n_points++)] = tip;
        obs.min_clearance_m = std::min(obs.min_clearance_m, near.clearance_m);
    }
    obs.v_max_actual = max_point_speed(g, q, dq_actual);
    obs.v_max_nominal = max_point_speed(g, q, dq_nominal);
    return obs;
}

double arm_person_clearance(const ArmGeometry& g, JointPos q, Vec2 person, double person_radius) {
    const ArmPose pose = forward_kinematics(g, q);
    const double c0 =
        capsule_disc_clearance(pose.base, pose.elbow, g.link_radius, person, person_radius);
    const double c1 =
        capsule_disc_clearance(pose.elbow, pose.tool, g.link_radius, person, person_radius);
    return std::min(c0, c1);
}

GuardInput make_guard_input(const CellObservation& obs, std::int64_t now_ns, bool budget_ok,
                            bool person_present) {
    GuardInput in;
    in.now_ns = now_ns;
    in.budget_ok = budget_ok;
    in.person_present = person_present;
    in.v_max_actual = obs.v_max_actual;
    in.v_max_nominal = obs.v_max_nominal;
    in.points = obs.points.data();
    in.n_points = obs.n_points;
    return in;
}

}  // namespace ms2mm
