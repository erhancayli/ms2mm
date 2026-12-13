// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "arm.hpp"
#include "geometry.hpp"
#include "person.hpp"
#include "testing.hpp"

using namespace ms2mm;

namespace {
constexpr double kPi = 3.14159265358979323846;
}

TEST_CASE(closest_point_interior_and_ends) {
    const Vec2 a{0.0, 0.0}, b{2.0, 0.0};
    SegmentPoint p = closest_point_on_segment(a, b, Vec2{0.5, 1.0});
    CHECK_NEAR(p.point.x, 0.5, 1e-12);
    CHECK_NEAR(p.point.y, 0.0, 1e-12);
    CHECK_NEAR(p.t, 0.25, 1e-12);
    p = closest_point_on_segment(a, b, Vec2{-3.0, 1.0});
    CHECK_NEAR(p.t, 0.0, 1e-12);
    p = closest_point_on_segment(a, b, Vec2{5.0, -1.0});
    CHECK_NEAR(p.t, 1.0, 1e-12);
    CHECK_NEAR(p.point.x, 2.0, 1e-12);
    p = closest_point_on_segment(a, a, Vec2{1.0, 1.0});  // degenerate segment
    CHECK_NEAR(p.t, 0.0, 1e-12);
    CHECK_NEAR(p.point.x, 0.0, 1e-12);
}

TEST_CASE(capsule_disc_clearance_values) {
    // Segment on the x axis, capsule radius 0.1; disc of radius 0.25 at y = 1.
    CHECK_NEAR(capsule_disc_clearance({0, 0}, {2, 0}, 0.1, {1.0, 1.0}, 0.25), 0.65, 1e-12);
    // Beyond the end: distance to the end point.
    CHECK_NEAR(capsule_disc_clearance({0, 0}, {2, 0}, 0.1, {5.0, 4.0}, 0.25), 5.0 - 0.35, 1e-12);
    // Overlap gives a negative value.
    CHECK(capsule_disc_clearance({0, 0}, {2, 0}, 0.1, {1.0, 0.2}, 0.25) < 0.0);
}

TEST_CASE(forward_kinematics_known_poses) {
    ArmGeometry g;  // l1 = 0.55, l2 = 0.45
    ArmPose p = forward_kinematics(g, JointPos{0.0, 0.0});
    CHECK_NEAR(p.tool.x, 1.0, 1e-12);
    CHECK_NEAR(p.tool.y, 0.0, 1e-12);
    p = forward_kinematics(g, JointPos{kPi / 2.0, 0.0});
    CHECK_NEAR(p.tool.x, 0.0, 1e-12);
    CHECK_NEAR(p.tool.y, 1.0, 1e-12);
    p = forward_kinematics(g, JointPos{0.0, kPi / 2.0});
    CHECK_NEAR(p.elbow.x, 0.55, 1e-12);
    CHECK_NEAR(p.tool.x, 0.55, 1e-12);
    CHECK_NEAR(p.tool.y, 0.45, 1e-12);
}

TEST_CASE(inverse_kinematics_round_trip_both_branches) {
    ArmGeometry g;
    g.base = Vec2{0.3, -0.2};
    Rng rng(7);
    int tested = 0;
    for (int i = 0; i < 2000; ++i) {
        const double r = 0.12 + 0.86 * rng.uniform01();  // inside the reachable ring
        const double a = 2.0 * kPi * rng.uniform01();
        const Vec2 target = g.base + r * unit_from_angle(a);
        for (int elbow : {1, -1}) {
            JointPos q;
            CHECK(inverse_kinematics(g, target, elbow, q));
            const ArmPose p = forward_kinematics(g, q);
            CHECK_NEAR(p.tool.x, target.x, 1e-9);
            CHECK_NEAR(p.tool.y, target.y, 1e-9);
            CHECK(elbow > 0 ? q.q2 >= 0.0 : q.q2 <= 0.0);
            ++tested;
        }
    }
    CHECK(tested == 4000);
}

TEST_CASE(inverse_kinematics_rejects_unreachable) {
    ArmGeometry g;
    JointPos q;
    CHECK(!inverse_kinematics(g, Vec2{1.2, 0.0}, 1, q));   // beyond l1 + l2
    CHECK(!inverse_kinematics(g, Vec2{0.05, 0.0}, 1, q));  // inside |l1 - l2|
    CHECK(inverse_kinematics(g, Vec2{1.0, 0.0}, 1, q));    // exactly at full reach
}

TEST_CASE(point_velocity_matches_finite_difference) {
    ArmGeometry g;
    Rng rng(11);
    const double h = 1e-6;
    for (int i = 0; i < 500; ++i) {
        const JointPos q{2.0 * kPi * rng.uniform01() - kPi, 2.0 * kPi * rng.uniform01() - kPi};
        const JointVel dq{4.0 * rng.uniform01() - 2.0, 4.0 * rng.uniform01() - 2.0};
        const double t = rng.uniform01();
        const JointPos q2{q.q1 + dq.dq1 * h, q.q2 + dq.dq2 * h};
        const ArmPose p0 = forward_kinematics(g, q);
        const ArmPose p1 = forward_kinematics(g, q2);
        // Points at fraction t on each link, moved by a tiny time step.
        const Vec2 l0a = p0.base + t * (p0.elbow - p0.base);
        const Vec2 l0b = p1.base + t * (p1.elbow - p1.base);
        const Vec2 l1a = p0.elbow + t * (p0.tool - p0.elbow);
        const Vec2 l1b = p1.elbow + t * (p1.tool - p1.elbow);
        const Vec2 fd0 = (1.0 / h) * (l0b - l0a);
        const Vec2 fd1 = (1.0 / h) * (l1b - l1a);
        const Vec2 v0 = link_point_velocity(g, q, dq, 0, t);
        const Vec2 v1 = link_point_velocity(g, q, dq, 1, t);
        CHECK_NEAR(v0.x, fd0.x, 1e-5);
        CHECK_NEAR(v0.y, fd0.y, 1e-5);
        CHECK_NEAR(v1.x, fd1.x, 1e-5);
        CHECK_NEAR(v1.y, fd1.y, 1e-5);
    }
}

TEST_CASE(max_point_speed_is_at_elbow_or_tool) {
    ArmGeometry g;
    Rng rng(3);
    for (int i = 0; i < 300; ++i) {
        const JointPos q{2.0 * kPi * rng.uniform01(), 2.0 * kPi * rng.uniform01()};
        const JointVel dq{6.0 * rng.uniform01() - 3.0, 6.0 * rng.uniform01() - 3.0};
        double sampled = 0.0;
        for (int link = 0; link < 2; ++link) {
            for (int k = 0; k <= 100; ++k) {
                const double t = k / 100.0;
                sampled = std::fmax(sampled, norm(link_point_velocity(g, q, dq, link, t)));
            }
        }
        CHECK_NEAR(max_point_speed(g, q, dq), sampled, 1e-12);
    }
}

TEST_CASE(wrap_angle_range) {
    CHECK_NEAR(wrap_angle(0.0), 0.0, 1e-15);
    CHECK_NEAR(wrap_angle(3.0 * kPi), kPi, 1e-12);
    CHECK_NEAR(wrap_angle(-kPi / 2.0 - 4.0 * kPi), -kPi / 2.0, 1e-12);
    for (double a = -20.0; a < 20.0; a += 0.37) {
        const double w = wrap_angle(a);
        CHECK(w > -kPi - 1e-12 && w <= kPi + 1e-12);
        CHECK_NEAR(std::cos(w), std::cos(a), 1e-9);
        CHECK_NEAR(std::sin(w), std::sin(a), 1e-9);
    }
}
