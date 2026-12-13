// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// Tests of the motion model and closed-loop scenario tests on the reference
// simulation. The key property: the robot never touches the person while it
// is still moving.
#include <cmath>
#include <cstdio>

#include "cell.hpp"
#include "cell_layout.hpp"
#include "motion.hpp"
#include "reference_sim.hpp"
#include "testing.hpp"

using namespace ms2mm;

namespace {

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kSec = 1'000'000'000;

void print_metrics(const char* label, const SimMetrics& m) {
    std::printf(
        "    [%s] placed=%d green=%.1fs yellow=%.1fs red=%.1fs failsafe=%.1fs "
        "pstops=%u gfs=%u rfs=%u stale=%u contact_moving=%d min_clear=%.3fm\n",
        label, m.placements, static_cast<double>(m.time_in_zone_ns[0]) * 1e-9,
        static_cast<double>(m.time_in_zone_ns[1]) * 1e-9,
        static_cast<double>(m.time_in_zone_ns[2]) * 1e-9,
        static_cast<double>(m.time_in_zone_ns[3]) * 1e-9, m.protective_stops, m.guardian_failsafe,
        m.robot_failsafe, m.stale_commands, m.contact_ticks_moving, m.min_true_clearance_m);
}

void play(ReferenceSim& sim, const char* id) {
    const cell::Scenario* s = cell::find_scenario(id);
    CHECK(s != nullptr);
    if (s != nullptr) {
        sim.play(s->steps, s->n_steps);
    }
}

const Vec2 kFarAway{0.10, 8.0};

}  // namespace

// ---------------------------------------------------------------- motion ----

TEST_CASE(smooth_step_properties) {
    CHECK_NEAR(smooth_step(0.0), 0.0, 0.0);
    CHECK_NEAR(smooth_step(1.0), 1.0, 1e-15);
    CHECK_NEAR(smooth_step(0.5), 0.5, 1e-15);
    CHECK_NEAR(smooth_step_rate(0.0), 0.0, 0.0);
    CHECK_NEAR(smooth_step_rate(1.0), 0.0, 0.0);
    CHECK_NEAR(smooth_step_rate(0.5), 1.875, 1e-15);
    for (double u = 0.01; u < 0.99; u += 0.01) {
        const double fd = (smooth_step(u + 1e-6) - smooth_step(u - 1e-6)) / 2e-6;
        CHECK_NEAR(smooth_step_rate(u), fd, 1e-6);
    }
}

TEST_CASE(delay_line_order_and_capacity) {
    DelayLine<int, 4> d;
    CHECK(d.push(10, 1));
    CHECK(d.push(20, 2));
    CHECK(d.push(20, 3));
    CHECK(d.push(30, 4));
    CHECK(!d.push(40, 5));  // full
    int v = 0;
    CHECK(!d.pop_due(9, v));
    CHECK(d.pop_due(20, v));
    CHECK(v == 3);  // newest of the due entries
    CHECK(d.size() == 1);
    CHECK(d.pop_due(100, v));
    CHECK(v == 4);
    CHECK(d.size() == 0);
}

TEST_CASE(governor_brakes_at_design_deceleration) {
    const GovernorLimits lim{2.0, 1.0};
    const double dt = 0.001;
    double s = 1.0;
    double t = 0.0;
    double dist = 0.0;
    while (s > 0.0 && t < 2.0) {
        s = govern_speed_fraction(s, 0.0, 1.0, 1.0, dt, lim);  // constant nominal 1 m/s
        dist += s * 1.0 * dt;
        t += dt;
    }
    CHECK_NEAR(t, 0.5, 2e-3);        // v / a
    CHECK_NEAR(dist, 0.25, 2e-3);    // v^2 / (2a)
}

TEST_CASE(governor_accelerates_and_handles_bad_targets) {
    const GovernorLimits lim{2.0, 1.0};
    double s = 0.0;
    for (int i = 0; i < 250; ++i) {
        s = govern_speed_fraction(s, 1.0, 1.0, 1.0, 0.001, lim);
    }
    CHECK_NEAR(s, 0.25, 1e-9);  // 1 m/s^2 for 0.25 s
    CHECK_NEAR(govern_speed_fraction(0.7, std::nan(""), 1.0, 1.0, 0.001, lim), 0.698, 1e-12);
    CHECK_NEAR(govern_speed_fraction(0.7, 0.0, 0.0, 0.0, 0.001, lim), 0.0, 0.0);  // standing still
    CHECK_NEAR(govern_speed_fraction(0.7, 5.0, 1.0, 1.0, 0.001, lim), 0.701, 1e-12);
}

TEST_CASE(trajectory_cycle_speed_and_continuity) {
    const ArmGeometry g = cell::arm();
    Vec2 places[cell::kPalletSlots];
    for (int i = 0; i < cell::kPalletSlots; ++i) {
        places[i] = cell::pallet_slot(i);
    }
    PalletTrajectory tr;
    CHECK(tr.build(g, cell::pick_point(), places, cell::kPalletSlots, cell::kPeakSpeed, cell::kDwell));
    CHECK(tr.segment_count() == 4 * cell::kPalletSlots);

    const double dt = 0.002;
    int placed = 0;
    double peak = 0.0;
    double max_jump = 0.0;
    JointPos prev = tr.position();
    double t = 0.0;
    while (placed < cell::kPalletSlots && t < 120.0) {
        placed += tr.advance(dt, 1.0);
        const JointPos q = tr.position();
        max_jump = std::fmax(max_jump, std::fabs(q.q1 - prev.q1) + std::fabs(q.q2 - prev.q2));
        prev = q;
        peak = std::fmax(peak, tr.nominal_peak_speed_now());
        t += dt;
    }
    std::printf("    full pallet (6 boxes) at 100 %%: %.2f s, peak point speed %.3f m/s\n", t, peak);
    CHECK(placed == cell::kPalletSlots);
    CHECK(peak <= cell::kPeakSpeed * 1.001);
    CHECK(peak >= cell::kPeakSpeed * 0.95);
    CHECK(max_jump < 0.02);  // no jumps between 2 ms steps

    // The sixth box completes on the pallet: the tool is at the last slot.
    const ArmPose pose = forward_kinematics(g, tr.position());
    CHECK(norm(pose.tool - cell::pallet_slot(cell::kPalletSlots - 1)) < 1e-6);
    // The next move brings it back to the conveyor (within a few seconds).
    double closest = 1e9;
    for (int i = 0; i < 2500; ++i) {
        tr.advance(dt, 1.0);
        const ArmPose later = forward_kinematics(g, tr.position());
        closest = std::fmin(closest, norm(later.tool - cell::pick_point()));
    }
    CHECK(closest < 1e-6);
}

TEST_CASE(trajectory_nominal_velocity_matches_motion) {
    const ArmGeometry g = cell::arm();
    Vec2 places[cell::kPalletSlots];
    for (int i = 0; i < cell::kPalletSlots; ++i) {
        places[i] = cell::pallet_slot(i);
    }
    PalletTrajectory tr;
    CHECK(tr.build(g, cell::pick_point(), places, cell::kPalletSlots, cell::kPeakSpeed, cell::kDwell));
    for (int i = 0; i < 2000; ++i) {
        const JointPos q0 = tr.position();
        const JointVel v = tr.nominal_velocity();
        tr.advance(1e-5, 1.0);
        const JointPos q1 = tr.position();
        // Away from segment boundaries the finite difference matches.
        if (std::fabs(v.dq1) > 1e-3) {
            CHECK_NEAR((q1.q1 - q0.q1) / 1e-5, v.dq1, 1e-2);
        }
        tr.advance(0.004, 1.0);
    }
}

TEST_CASE(trajectory_stopping_distance_matches_equation) {
    // Brake from the fastest part of a move and compare the distance the
    // fastest point travels with v^2 / (2a), the S_s term for that point.
    const ArmGeometry g = cell::arm();
    Vec2 places[cell::kPalletSlots];
    for (int i = 0; i < cell::kPalletSlots; ++i) {
        places[i] = cell::pallet_slot(i);
    }
    PalletTrajectory tr;
    CHECK(tr.build(g, cell::pick_point(), places, cell::kPalletSlots, cell::kPeakSpeed, cell::kDwell));
    const GovernorLimits lim{2.0, 1.0};
    const double dt = 0.0005;
    // Run until the fastest point is near its peak.
    int guard = 0;
    while (tr.nominal_peak_speed_now() < 0.98 * cell::kPeakSpeed && guard++ < 100000) {
        tr.advance(dt, 1.0);
    }
    const double v0 = tr.nominal_peak_speed_now();
    double s = 1.0;
    double travelled = 0.0;
    ArmPose prev = forward_kinematics(g, tr.position());
    while (s > 0.0) {
        const double vn = tr.nominal_peak_speed_now();
        const double vnext = tr.nominal_peak_speed_after(dt, s);
        s = govern_speed_fraction(s, 0.0, vn, vnext, dt, lim);
        tr.advance(dt, s);
        const ArmPose p = forward_kinematics(g, tr.position());
        travelled += std::fmax(norm(p.tool - prev.tool), norm(p.elbow - prev.elbow));
        prev = p;
    }
    const double expected = v0 * v0 / (2.0 * lim.decel_mps2);
    std::printf("    braking from %.3f m/s: travelled %.4f m, v^2/2a = %.4f m\n", v0, travelled, expected);
    CHECK(travelled <= expected * 1.02 + 1e-4);
    CHECK(travelled >= expected * 0.80);
}

// ----------------------------------------------------- closed-loop sim ----

TEST_CASE(sim_without_person_runs_at_full_speed) {
    ReferenceSim sim(SimConfig{});
    CHECK(sim.ok());
    sim.place_person(kFarAway);
    sim.run_for(40 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("no person", m);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(m.protective_stops == 0);
    CHECK(m.robot_failsafe == 0);
    CHECK(m.guardian_failsafe == 0);
    CHECK(m.placements >= 6);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::Yellow)] == 0);
    CHECK(sim.zone() == Zone::Green);
}

TEST_CASE(sim_person_at_home_does_not_disturb) {
    ReferenceSim sim(SimConfig{});
    sim.place_person(cell::person_home());
    sim.run_for(40 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("person at home", m);
    CHECK(m.protective_stops == 0);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::Yellow)] == 0);
}

TEST_CASE(sim_pallet_change_stops_before_contact_and_resumes) {
    ReferenceSim sim(SimConfig{});
    sim.place_person(cell::person_home());
    sim.run_for(6 * kSec);
    const int placed_before = sim.metrics().placements;
    play(sim, "pallet-change");
    sim.run_for(14 * kSec);
    const int placed_mid = sim.metrics().placements;
    sim.run_for(16 * kSec);  // person gone: production continues
    const SimMetrics& m = sim.metrics();
    print_metrics("pallet change", m);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(m.protective_stops >= 1);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::Red)] > 0);
    CHECK(m.robot_failsafe == 0);
    CHECK(m.min_true_clearance_m >= 0.0);  // the person never overlaps the standing robot
    CHECK(sim.zone() == Zone::Green);
    CHECK(m.placements > placed_mid);
    CHECK(placed_mid >= placed_before);
}

TEST_CASE(sim_observer_causes_slowdown_not_stop) {
    ReferenceSim sim(SimConfig{});
    sim.place_person(cell::person_home());
    sim.run_for(4 * kSec);
    play(sim, "observer");
    sim.run_for(16 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("observer", m);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::Yellow)] > 500 * kMs);
    CHECK(m.protective_stops == 0);
    CHECK(m.placements >= 2);  // production continues, only slower
}

TEST_CASE(sim_walk_by_slows_without_contact) {
    ReferenceSim sim(SimConfig{});
    sim.place_person(cell::person_home());
    sim.run_for(4 * kSec);
    play(sim, "walk-by");
    sim.run_for(10 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("walk-by", m);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(m.robot_failsafe == 0);
}

TEST_CASE(sim_fast_approach_stops_before_contact) {
    ReferenceSim sim(SimConfig{});
    sim.place_person(cell::person_home());
    sim.run_for(4 * kSec);
    play(sim, "fast-approach");
    sim.run_for(12 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("fast approach", m);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::Red)] > 0);
}

TEST_CASE(sim_many_seeds_never_touch_while_moving) {
    int runs = 0;
    for (std::uint64_t seed = 1; seed <= 12; ++seed) {
        for (const char* id : {"pallet-change", "fast-approach", "walk-by"}) {
            SimConfig cfg;
            cfg.seed = seed;
            ReferenceSim sim(cfg);
            sim.place_person(cell::person_home());
            sim.run_for(static_cast<std::int64_t>(2 + seed % 5) * kSec);  // different robot phase
            play(sim, id);
            sim.run_for(14 * kSec);
            CHECK(sim.metrics().contact_ticks_moving == 0);
            ++runs;
        }
    }
    CHECK(runs == 36);
}

TEST_CASE(sim_guardian_outage_gives_failsafe_stop_and_recovery) {
    SimConfig cfg;
    cfg.outage_from_ns = 8 * kSec;
    cfg.outage_to_ns = 8 * kSec + 300 * kMs;
    ReferenceSim sim(cfg);
    sim.place_person(cell::person_home());
    sim.run_for(20 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("guardian outage", m);
    CHECK(m.robot_failsafe == 1);
    CHECK(m.guardian_failsafe == 1);
    CHECK(m.time_in_zone_ns[static_cast<int>(Zone::FailSafe)] > 1 * kSec);
    CHECK(m.contact_ticks_moving == 0);
    CHECK(sim.zone() == Zone::Green);
}

TEST_CASE(sim_outage_during_approach_still_no_contact) {
    SimConfig cfg;
    cfg.outage_from_ns = 5 * kSec + 600 * kMs;
    cfg.outage_to_ns = 5 * kSec + 900 * kMs;
    ReferenceSim sim(cfg);
    sim.place_person(cell::person_home());
    sim.run_for(4 * kSec);
    play(sim, "fast-approach");
    sim.run_for(12 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("outage + approach", m);
    CHECK(m.contact_ticks_moving == 0);
}

TEST_CASE(sim_chain_slower_than_budget_never_moves_on_stale_data) {
    SimConfig cfg;
    cfg.chain_latency_ns = 12 * kMs;  // the decide budget is 10 ms
    ReferenceSim sim(cfg);
    sim.place_person(cell::person_home());
    sim.run_for(10 * kSec);
    const SimMetrics& m = sim.metrics();
    print_metrics("chain too slow", m);
    CHECK(m.stale_commands > 0);
    CHECK(m.placements == 0);
    CHECK(m.contact_ticks_moving == 0);
}

TEST_CASE(sim_negative_control_without_safety_touches_person) {
    // Proves the contact detector works: with the safety function disabled the
    // same scenario produces contact while the robot moves.
    SimConfig cfg;
    cfg.safety_enabled = false;
    ReferenceSim sim(cfg);
    sim.place_person(cell::person_home());
    sim.run_for(2 * kSec);
    play(sim, "pallet-change");
    sim.run_for(14 * kSec);
    print_metrics("no safety (control)", sim.metrics());
    CHECK(sim.metrics().contact_ticks_moving > 0);
}
