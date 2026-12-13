// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// Tests of the reaction budget, the guardian decision logic, the robot-side
// safety function and the guardian core.
#include <cmath>
#include <limits>

#include "budget.hpp"
#include "cell_layout.hpp"
#include "guard_logic.hpp"
#include "guardian_core.hpp"
#include "robot_safety.hpp"
#include "testing.hpp"

using namespace ms2mm;

namespace {

constexpr std::int64_t kMs = 1'000'000;

// The cell configuration with the warning margin fixed at 0.25 m: the
// expected values in these tests were worked out by hand for that margin.
GuardConfig hand_config() {
    GuardConfig cfg = cell::guard_config(cell::budget());
    cfg.warning_margin_m = 0.25;
    return cfg;
}

GuardInput one_point(std::int64_t now, double clearance, double v_dir_act, double v_dir_nom,
                     double v_max_act, double v_max_nom, PointObservation& storage,
                     bool budget_ok = true) {
    storage = PointObservation{};
    storage.clearance_m = clearance;
    storage.v_dir_actual = v_dir_act;
    storage.v_dir_nominal = v_dir_nom;
    GuardInput in;
    in.now_ns = now;
    in.budget_ok = budget_ok;
    in.person_present = true;
    in.v_max_actual = v_max_act;
    in.v_max_nominal = v_max_nom;
    in.points = &storage;
    in.n_points = 1;
    return in;
}

// Runs the logic with no person and a healthy budget until it leaves start-up.
void warm_up(GuardLogic& g, std::int64_t& now) {
    GuardInput in;
    in.budget_ok = true;
    in.person_present = false;
    for (int i = 0; i < 150; ++i) {
        now += 10 * kMs;
        in.now_ns = now;
        g.step(in);
    }
}

}  // namespace

// ---------------------------------------------------------------- budget ----

TEST_CASE(budget_defaults) {
    const ReactionBudget b = cell::budget();
    CHECK(budget_valid(b));
    CHECK(b.total_ns() == 120 * kMs);
    CHECK(b.info_age_limit_ns() == 30 * kMs);
    CHECK_NEAR(b.total_s(), 0.120, 1e-15);
    ReactionBudget bad = b;
    bad.sample_period_ns = 25 * kMs;  // slower than the detect budget allows
    CHECK(!budget_valid(bad));
}

TEST_CASE(budget_sample_gap_and_decision_age) {
    const ReactionBudget b = cell::budget();
    CHECK(check_sample_gap(b, 0, 10 * kMs) == BudgetEvent::None);
    CHECK(check_sample_gap(b, 0, 20 * kMs) == BudgetEvent::None);
    CHECK(check_sample_gap(b, 0, 20 * kMs + 1) == BudgetEvent::SampleGap);
    CHECK(check_sample_gap(b, 5, 5) == BudgetEvent::SampleGap);
    CHECK(check_sample_gap(b, 9, 5) == BudgetEvent::SampleGap);
    CHECK(check_decision_age(b, 100, 100) == BudgetEvent::None);
    CHECK(check_decision_age(b, 0, 10 * kMs) == BudgetEvent::None);
    CHECK(check_decision_age(b, 0, 10 * kMs + 1) == BudgetEvent::LateDecision);
    CHECK(check_decision_age(b, 50, 49) == BudgetEvent::LateDecision);
}

TEST_CASE(watchdog_freshness) {
    const ReactionBudget b = cell::budget();
    CommandWatchdog wd(b);
    CHECK(wd.expired(0));  // no information yet
    CHECK(wd.on_command(100 * kMs, 101 * kMs) == BudgetEvent::None);
    CHECK(!wd.expired(130 * kMs));  // info age exactly 30 ms: still fine
    CHECK(wd.expired(130 * kMs + 1));
    CHECK(wd.on_command(90 * kMs, 100 * kMs + 1) == BudgetEvent::StaleCommand);  // 10 ms + 1 ns old
    CHECK(wd.on_command(80 * kMs, 81 * kMs) == BudgetEvent::None);  // fresh but older sample
    CHECK(wd.newest_sample_ns() == 100 * kMs);  // never moves backwards
    CHECK(wd.on_command(200 * kMs, 199 * kMs) == BudgetEvent::StaleCommand);  // from the future
}

// ----------------------------------------------------------- guard logic ----

TEST_CASE(cell_warning_margin_follows_reaction_budget) {
    // (1.6 + 1.0) m/s * 0.120 s = 0.312 m, rounded up to 0.35 m.
    CHECK_NEAR(cell::guard_config(cell::budget()).warning_margin_m, 0.35, 1e-12);
    ReactionBudget slow = cell::budget();
    slow.robot_ns = 170'000'000;  // T_r = 0.2 s -> 0.52 m -> 0.55 m
    CHECK_NEAR(cell::guard_config(slow).warning_margin_m, 0.55, 1e-12);
}

TEST_CASE(guard_starts_in_failsafe_and_needs_healthy_dwell) {
    GuardLogic g(hand_config());
    GuardInput in;
    in.person_present = false;
    in.budget_ok = true;
    in.now_ns = 0;
    GuardDecision d = g.step(in);
    CHECK(d.zone == Zone::FailSafe);
    CHECK(d.cause == StopCause::Startup);
    CHECK_NEAR(d.speed_fraction, 0.0, 0.0);
    in.now_ns = 999 * kMs;
    CHECK(g.step(in).zone == Zone::FailSafe);
    in.now_ns = 1000 * kMs;
    d = g.step(in);
    CHECK(d.zone == Zone::Green);
    CHECK_NEAR(d.speed_fraction, 1.0, 0.0);
}

TEST_CASE(guard_zones_follow_separation) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    PointObservation pt;

    // Far: full speed. Green needs d >= 1.692 + 0.25 for v = 1 m/s.
    now += 10 * kMs;
    GuardDecision d = g.step(one_point(now, 2.5, 1.0, 1.0, 1.0, 1.0, pt));
    CHECK(d.zone == Zone::Green);
    CHECK_NEAR(d.speed_fraction, 1.0, 0.0);

    // Closer: scaled speed. With d - 0.25 = 1.25 m the allowed override is
    // the root of 0.25 s^2 + 0.92 s - 0.728 = 0.
    now += 10 * kMs;
    d = g.step(one_point(now, 1.5, 0.6, 1.0, 0.6, 1.0, pt));
    CHECK(d.zone == Zone::Yellow);
    const double expected = (2.0 * 0.728) / (0.92 + std::sqrt(0.92 * 0.92 + 4.0 * 0.25 * 0.728));
    CHECK_NEAR(d.speed_fraction, expected, 1e-12);

    // Too close for the actual speed: protective stop.
    now += 10 * kMs;
    d = g.step(one_point(now, 0.7, 0.5, 1.0, 0.5, 1.0, pt));
    CHECK(d.violation);
    CHECK(d.zone == Zone::Red);
    CHECK(d.cause == StopCause::Separation);
    CHECK_NEAR(d.speed_fraction, 0.0, 0.0);
    CHECK(g.stats().protective_stops == 1);

    // Person leaves a little: restart needs clearance for 0.2 of speed after
    // warning margin + hysteresis (about 1.066 m here) held for 0.5 s.
    for (int i = 0; i < 100; ++i) {
        now += 10 * kMs;
        d = g.step(one_point(now, 1.0, 0.0, 1.0, 0.0, 1.0, pt));
        CHECK(d.zone == Zone::Red);
    }
    now += 10 * kMs;
    d = g.step(one_point(now, 1.2, 0.0, 1.0, 0.0, 1.0, pt));
    CHECK(d.zone == Zone::Red);  // condition just started to hold
    const std::int64_t since = now;
    while (now - since < 490 * kMs) {
        now += 10 * kMs;
        d = g.step(one_point(now, 1.2, 0.0, 1.0, 0.0, 1.0, pt));
        CHECK(d.zone == Zone::Red);
    }
    now += 10 * kMs;
    d = g.step(one_point(now, 1.2, 0.0, 1.0, 0.0, 1.0, pt));
    CHECK(d.zone == Zone::Yellow);
    CHECK(d.speed_fraction >= 0.2);
    CHECK(g.stats().restarts == 2);  // start-up release + this restart
}

TEST_CASE(guard_restart_timer_resets_when_person_returns) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    PointObservation pt;
    now += 10 * kMs;
    g.step(one_point(now, 0.6, 0.5, 1.0, 0.5, 1.0, pt));  // stop
    for (int i = 0; i < 30; ++i) {  // 300 ms clear
        now += 10 * kMs;
        g.step(one_point(now, 1.3, 0.0, 1.0, 0.0, 1.0, pt));
    }
    now += 10 * kMs;
    g.step(one_point(now, 0.9, 0.0, 1.0, 0.0, 1.0, pt));  // back too close
    for (int i = 0; i < 30; ++i) {  // another 300 ms clear: not enough in one piece
        now += 10 * kMs;
        CHECK(g.step(one_point(now, 1.3, 0.0, 1.0, 0.0, 1.0, pt)).zone == Zone::Red);
    }
}

TEST_CASE(guard_speed_floor_stops_instead_of_crawling) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    PointObservation pt;
    // Robot momentarily standing (no violation) but heading to the person and
    // the separation allows almost nothing.
    now += 10 * kMs;
    const GuardDecision d = g.step(one_point(now, 0.80, 0.0, 1.0, 0.0, 1.0, pt));
    CHECK(!d.violation);
    CHECK(d.zone == Zone::Red);
    CHECK(d.cause == StopCause::SpeedFloor);
}

TEST_CASE(guard_moving_away_allows_more_speed) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    PointObservation pt;
    // 1.1 m away, robot moving away (directed speed 0), fastest point 1 m/s:
    // S_p(0) part with the stopping time is 1.6*(0.12+0.5)+0.33 = 1.322 > 1.1-0.25,
    // so the robot must slow down a little even when moving away ...
    now += 10 * kMs;
    GuardDecision d = g.step(one_point(now, 1.1, 0.0, 0.0, 0.5, 1.0, pt));
    CHECK(d.zone == Zone::Yellow);
    // ... but far less than if it were heading straight at the person.
    now += 10 * kMs;
    PointObservation pt2;
    GuardDecision toward = g.step(one_point(now, 1.1, 0.5, 1.0, 0.5, 1.0, pt2));
    CHECK(toward.speed_fraction < d.speed_fraction);
}

TEST_CASE(guard_budget_failure_is_failsafe_and_recovers) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    GuardInput in;
    in.person_present = false;
    in.budget_ok = false;
    now += 10 * kMs;
    in.now_ns = now;
    GuardDecision d = g.step(in);
    CHECK(d.zone == Zone::FailSafe);
    CHECK(d.cause == StopCause::Budget);
    CHECK(g.stats().failsafe_stops == 1);
    in.budget_ok = true;
    for (int i = 0; i < 100; ++i) {  // healthy from the first of these steps
        now += 10 * kMs;
        in.now_ns = now;
        CHECK(g.step(in).zone == Zone::FailSafe);
    }
    now += 10 * kMs;
    in.now_ns = now;
    CHECK(g.step(in).zone == Zone::Green);
}

TEST_CASE(guard_manual_reset_mode) {
    GuardConfig cfg = hand_config();
    cfg.failsafe_auto_reset = false;
    GuardLogic g(cfg);
    GuardInput in;
    in.person_present = false;
    in.budget_ok = true;
    std::int64_t now = 0;
    for (int i = 0; i < 300; ++i) {
        now += 10 * kMs;
        in.now_ns = now;
        CHECK(g.step(in).zone == Zone::FailSafe);  // healthy, but nobody reset it
    }
    g.operator_reset();
    now += 10 * kMs;
    in.now_ns = now;
    CHECK(g.step(in).zone == Zone::Green);
}

TEST_CASE(guard_bad_inputs_stop_the_robot) {
    GuardLogic g(hand_config());
    std::int64_t now = 0;
    warm_up(g, now);
    PointObservation pt;
    now += 10 * kMs;
    GuardDecision d = g.step(one_point(now, std::numeric_limits<double>::quiet_NaN(), 0.2, 1.0,
                                       0.2, 1.0, pt));
    CHECK(d.violation);
    CHECK(d.zone == Zone::Red);

    GuardLogic g2(hand_config());
    now = 0;
    warm_up(g2, now);
    GuardInput in;  // a person, but no geometry
    in.person_present = true;
    in.budget_ok = true;
    now += 10 * kMs;
    in.now_ns = now;
    d = g2.step(in);
    CHECK(d.violation);
    CHECK(d.zone == Zone::Red);
}

// ---------------------------------------------------------- robot safety ----

TEST_CASE(robot_safety_startup_delay_and_release) {
    const ReactionBudget b = cell::budget();
    RobotSafety rs(RobotSafetyConfig{b, 1000 * kMs, true});
    CHECK(rs.failsafe_latched());
    std::int64_t now = 0;
    std::int64_t release_at = -1;
    for (int i = 0; i < 200; ++i) {  // commands every 10 ms, 1 ms after their sample
        now += 10 * kMs;
        rs.on_command(now - 1 * kMs, now, 1.0);
        rs.tick(now);
        if (release_at < 0 && !rs.failsafe_latched()) {
            release_at = now;
        }
    }
    CHECK(release_at >= 1000 * kMs);
    CHECK(release_at <= 1020 * kMs);
    CHECK_NEAR(rs.target(), 1.0, 0.0);
    CHECK(rs.stats().failsafe_stops == 0);  // start-up is not an event
}

TEST_CASE(robot_safety_applies_commands_after_reaction_time) {
    const ReactionBudget b = cell::budget();
    RobotSafety rs(RobotSafetyConfig{b, 1000 * kMs, true});
    std::int64_t now = 0;
    for (int i = 0; i < 150; ++i) {
        now += 10 * kMs;
        rs.on_command(now - kMs, now, 1.0);
        rs.tick(now);
    }
    CHECK_NEAR(rs.target(), 1.0, 0.0);
    // Command 0.3 at time T: still 1.0 until T + 90 ms.
    now += 10 * kMs;
    const std::int64_t t_cmd = now;
    rs.on_command(now - kMs, now, 0.3);
    rs.tick(now);
    for (std::int64_t t = t_cmd + kMs; t < t_cmd + 90 * kMs; t += kMs) {
        if ((t - t_cmd) % (10 * kMs) == 0) {
            rs.on_command(t - kMs, t, 0.3);
        }
        CHECK_NEAR(rs.tick(t), 1.0, 0.0);
    }
    CHECK_NEAR(rs.tick(t_cmd + 90 * kMs), 0.3, 0.0);
}

TEST_CASE(robot_safety_failsafe_within_total_budget) {
    const ReactionBudget b = cell::budget();
    RobotSafety rs(RobotSafetyConfig{b, 1000 * kMs, true});
    std::int64_t now = 0;
    std::int64_t last_sample = 0;
    for (int i = 0; i < 150; ++i) {
        now += 10 * kMs;
        last_sample = now - kMs;
        rs.on_command(last_sample, now, 1.0);
        rs.tick(now);
    }
    // Silence from here on (guardian dead). Tick at 1 ms resolution.
    std::int64_t stop_effective = -1;
    for (std::int64_t t = now + kMs; t < now + 400 * kMs; t += kMs) {
        if (rs.tick(t) == 0.0 && stop_effective < 0) {
            stop_effective = t;
        }
    }
    CHECK(rs.stats().failsafe_stops == 1);
    // Information expires 30 ms after the last sample, the stop takes effect
    // 90 ms later: never later than T_r = 120 ms after the last sample.
    CHECK(stop_effective > 0);
    CHECK(stop_effective - last_sample <= b.total_ns() + kMs);
    CHECK(stop_effective - last_sample >= b.total_ns() - kMs);
}

TEST_CASE(robot_safety_stale_commands_only_slow_down) {
    const ReactionBudget b = cell::budget();
    RobotSafety rs(RobotSafetyConfig{b, 1000 * kMs, true});
    std::int64_t now = 0;
    for (int i = 0; i < 150; ++i) {
        now += 10 * kMs;
        rs.on_command(now - kMs, now, 0.5);
        rs.tick(now);
    }
    CHECK_NEAR(rs.target(), 0.5, 0.0);
    now += 10 * kMs;
    rs.on_command(now - 15 * kMs, now, 1.0);  // stale and faster: ignored
    rs.on_command(now - kMs, now, 0.5);       // keep the stream fresh
    for (int i = 0; i < 10; ++i) {
        now += 10 * kMs;
        rs.on_command(now - kMs, now, 0.5);
        rs.tick(now);
    }
    CHECK_NEAR(rs.target(), 0.5, 0.0);
    CHECK(rs.stats().stale == 1);
    now += 10 * kMs;
    rs.on_command(now - 15 * kMs, now, 0.0);  // stale but slower: applied
    for (int i = 0; i < 10; ++i) {
        now += 10 * kMs;
        rs.tick(now);
    }
    CHECK_NEAR(rs.target(), 0.0, 0.0);
}

// --------------------------------------------------------- guardian core ----

TEST_CASE(guardian_core_detects_gaps_late_decisions_and_silence) {
    GuardianConfig cfg;
    cfg.budget = cell::budget();
    cfg.guard = cell::guard_config(cfg.budget);
    cfg.arm = cell::arm();
    GuardianCore gc(cfg);
    RobotSnapshot robot;
    robot.valid = true;
    robot.q = JointPos{0.0, 1.0};
    const Vec2 far{3.0, 3.0};
    std::int64_t t = 0;
    GuardianResult r;
    for (int i = 0; i < 120; ++i) {
        t += 10 * kMs;
        r = gc.on_sample(t, true, far, robot, t + kMs);
    }
    CHECK(r.decision.zone == Zone::Green);
    CHECK(gc.stats().sample_gaps == 0);

    t += 25 * kMs;  // gap larger than the 20 ms detect budget
    r = gc.on_sample(t, true, far, robot, t + kMs);
    CHECK(r.budget_event == BudgetEvent::SampleGap);
    CHECK(r.decision.zone == Zone::FailSafe);

    t += 10 * kMs;
    r = gc.on_sample(t, true, far, robot, t + 11 * kMs);  // decided too late
    CHECK(r.budget_event == BudgetEvent::LateDecision);
    CHECK(gc.stats().late_decisions == 1);

    // Sensor goes silent: on_tick reports it once, without double counting.
    GuardianResult s;
    CHECK(!gc.on_tick(t + 20 * kMs, robot, s));
    CHECK(gc.on_tick(t + 21 * kMs, robot, s));
    CHECK(s.decision.zone == Zone::FailSafe);
    CHECK(gc.on_tick(t + 40 * kMs, robot, s));
    CHECK(gc.stats().silent_sensor == 1);
    t += 200 * kMs;
    r = gc.on_sample(t, true, far, robot, t + kMs);  // first sample after silence
    CHECK(r.budget_event == BudgetEvent::None);
    CHECK(gc.stats().sample_gaps == 1);

    // Missing robot state counts as a budget failure.
    RobotSnapshot missing;
    t += 10 * kMs;
    r = gc.on_sample(t, true, far, missing, t + kMs);
    CHECK(r.decision.zone == Zone::FailSafe);
    CHECK(gc.stats().robot_state_missing == 1);
}

TEST_CASE(desktop_vm_profile_costs_millimetres) {
    const ReactionBudget rt = cell::budget(cell::BudgetProfile::RealTime);
    const ReactionBudget vm = cell::budget(cell::BudgetProfile::DesktopVm);
    CHECK(budget_valid(rt));
    CHECK(budget_valid(vm));
    CHECK(rt.total_ns() == 120'000'000);
    CHECK(vm.total_ns() == 180'000'000);
    // The default profile is the real-time one.
    CHECK(cell::budget_profile() == cell::BudgetProfile::RealTime);
    CHECK(cell::budget().total_ns() == rt.total_ns());
    // A larger budget means a larger protective distance and warning margin.
    const GuardConfig g_rt = cell::guard_config(rt);
    const GuardConfig g_vm = cell::guard_config(vm);
    const SsmBreakdown a = protective_separation(1.0, 1.0, g_rt.ssm);
    const SsmBreakdown b = protective_separation(1.0, 1.0, g_vm.ssm);
    CHECK(b.s_p > a.s_p);
    CHECK(g_vm.warning_margin_m > g_rt.warning_margin_m);
    // Switching the profile switches budget(); switch back for other tests.
    cell::set_budget_profile(cell::BudgetProfile::DesktopVm);
    CHECK(cell::budget().total_ns() == vm.total_ns());
    cell::set_budget_profile(cell::BudgetProfile::RealTime);
}
