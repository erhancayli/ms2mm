// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// Tests of the separation equation, the approach-speed rule and the inverse
// (largest allowed speed). Sources of the reference values are in README.
#include <cmath>
#include <limits>

#include "cell_layout.hpp"
#include "ssm.hpp"
#include "testing.hpp"

using namespace ms2mm;

TEST_CASE(worked_example_gives_1_90_m) {
    // Wang et al., arXiv:2607.22877v5, Sec. 4.1: v_h = 1.6, v_r = 1.0, a = 2.0,
    // T_r = 0.2, C + Z_d + Z_r = 0.33  ->  S_p = 1.90 m.
    const SsmParams p = cell::worked_example_params();
    CHECK(ssm_params_valid(p));
    const SsmBreakdown b = separation_with_person_speed(1.6, 1.0, 1.0, p);
    CHECK_NEAR(b.t_s, 0.5, 1e-12);   // T_s = v / a
    CHECK_NEAR(b.s_h, 1.12, 1e-12);  // 1.6 * (0.2 + 0.5)
    CHECK_NEAR(b.s_r, 0.20, 1e-12);  // 1.0 * 0.2
    CHECK_NEAR(b.s_s, 0.25, 1e-12);  // 1.0^2 / (2 * 2.0)
    CHECK_NEAR(b.c_z, 0.33, 1e-12);
    CHECK_NEAR(b.s_p, 1.90, 1e-12);
    // Same through the public entry point (fixed person speed preset).
    CHECK_NEAR(protective_separation(1.0, 1.0, p).s_p, 1.90, 1e-12);
}

TEST_CASE(worked_example_with_approach_rule_is_unchanged) {
    // With the rule the 2.0 m/s pass gives 2.18 m (>= 0.5 m), so the 1.6 m/s
    // pass is used: the result is again 1.90 m.
    SsmParams p = cell::worked_example_params();
    p.approach_rule = true;
    const SsmBreakdown first = separation_with_person_speed(2.0, 1.0, 1.0, p);
    CHECK_NEAR(first.s_p, 2.18, 1e-12);
    const SsmBreakdown b = protective_separation(1.0, 1.0, p);
    CHECK(b.approach == Approach::Walk);
    CHECK_NEAR(b.s_p, 1.90, 1e-12);
}

TEST_CASE(approach_rule_hand_branch) {
    SsmParams p;
    p.reaction_time_s = 0.05;
    p.intrusion_m = 0.10;
    p.human_uncert_m = 0.0;
    p.robot_uncert_m = 0.0;
    const SsmBreakdown b = protective_separation(0.0, 0.0, p);  // 2.0 * 0.05 + 0.10 = 0.20
    CHECK(b.approach == Approach::Hand);
    CHECK_NEAR(b.v_h, 2.0, 1e-12);
    CHECK_NEAR(b.s_p, 0.20, 1e-12);
}

TEST_CASE(approach_rule_floor_branch) {
    SsmParams p;
    p.reaction_time_s = 0.12;
    p.intrusion_m = 0.28;
    p.human_uncert_m = 0.0;
    p.robot_uncert_m = 0.0;
    // 2.0 m/s: 0.24 + 0.28 = 0.52 (>= 0.5) -> 1.6 m/s: 0.192 + 0.28 = 0.472 -> floor 0.5
    const SsmBreakdown b = protective_separation(0.0, 0.0, p);
    CHECK(b.approach == Approach::Floor);
    CHECK_NEAR(b.s_p, 0.5, 1e-12);
    CHECK_NEAR(mm_per_ms(b), 0.0, 1e-12);
}

TEST_CASE(approach_rule_walk_branch_default_cell) {
    const SsmParams p = cell::guard_config(cell::budget()).ssm;
    CHECK_NEAR(p.reaction_time_s, 0.120, 1e-12);
    // 1.6 * (0.12 + 0.5) + 1.0 * 0.12 + 0.25 + 0.33 = 1.692
    const SsmBreakdown b = protective_separation(1.0, 1.0, p);
    CHECK(b.approach == Approach::Walk);
    CHECK_NEAR(b.s_p, 1.692, 1e-12);
}

TEST_CASE(directed_speed_and_fastest_point) {
    const SsmParams p = cell::guard_config(cell::budget()).ssm;
    // Moving away counts as zero directed speed ...
    const SsmBreakdown away = protective_separation(-0.8, 1.0, p);
    CHECK_NEAR(away.v_r, 0.0, 1e-15);
    CHECK_NEAR(away.s_r, 0.0, 1e-15);
    CHECK_NEAR(away.s_s, 0.0, 1e-15);
    // ... but the stopping time of the robot still lets the person approach.
    CHECK_NEAR(away.t_s, 0.5, 1e-12);
    CHECK_NEAR(away.s_h, 1.6 * (0.12 + 0.5), 1e-12);
    // A fastest-point speed below the directed speed is corrected upward.
    const SsmBreakdown fixed = protective_separation(1.0, 0.2, p);
    CHECK_NEAR(fixed.v_max, 1.0, 1e-15);
    // S_s = v_r * T_s / 2 for a point slower than the fastest one.
    const SsmBreakdown slow_point = protective_separation(0.4, 1.0, p);
    CHECK_NEAR(slow_point.s_s, 0.5 * 0.4 * 0.5, 1e-12);
}

TEST_CASE(every_millisecond_costs_v_h_plus_v_r_millimetres) {
    SsmParams p = cell::guard_config(cell::budget()).ssm;
    const SsmBreakdown base = protective_separation(1.0, 1.0, p);
    p.reaction_time_s += 0.001;
    const SsmBreakdown plus = protective_separation(1.0, 1.0, p);
    const double grown_mm = (plus.s_p - base.s_p) * 1000.0;
    CHECK_NEAR(grown_mm, 2.6, 1e-9);  // 1.6 m/s + 1.0 m/s = 2.6 mm per ms
    CHECK_NEAR(mm_per_ms(base), 2.6, 1e-12);
}

TEST_CASE(light_curtain_sanity_2mm_per_ms) {
    // For a standing robot and the 2.0 m/s pass, 1 ms more reaction time adds
    // 2 mm, matching the light-curtain example (2000 mm/s * 1 ms) on Keyence's
    // safety-distance page.
    SsmParams p;
    p.reaction_time_s = 0.05;
    p.intrusion_m = 0.0;
    p.human_uncert_m = 0.0;
    p.robot_uncert_m = 0.0;
    const double a = protective_separation(0.0, 0.0, p).s_p;
    p.reaction_time_s = 0.051;
    const double b = protective_separation(0.0, 0.0, p).s_p;
    CHECK_NEAR((b - a) * 1000.0, 2.0, 1e-9);
}

TEST_CASE(max_speed_worked_example_inverse) {
    const SsmParams p = cell::worked_example_params();
    const SpeedLimit lim = max_speed_fraction(1.90, 1.0, 1.0, p);
    CHECK(lim.feasible);
    CHECK_NEAR(lim.fraction, 1.0, 1e-12);
}

TEST_CASE(max_speed_inverse_consistency_grid) {
    const SsmParams p = cell::guard_config(cell::budget()).ssm;
    const double v_r_list[] = {0.0, 0.3, 0.8, 1.0};
    int checked = 0;
    for (double d = 0.20; d <= 3.0; d += 0.013) {
        for (double vr : v_r_list) {
            for (double vm : {vr, 1.0}) {
                if (vm <= 0.0) {
                    continue;
                }
                const SpeedLimit lim = max_speed_fraction(d, vr, vm, p);
                const double s0 = protective_separation(0.0, 0.0, p).s_p;
                const double s0_branch =
                    separation_with_person_speed(d < 0.5 ? 2.0 : 1.6, 0.0, 0.0, p).s_p;
                CHECK(lim.feasible == (s0_branch <= d));
                if (!lim.feasible) {
                    CHECK(d < s0 + 1e-12);
                    continue;
                }
                CHECK(std::isfinite(lim.fraction));
                const double at = protective_separation(lim.fraction * vr, lim.fraction * vm, p).s_p;
                CHECK_NEAR(at, d, 1e-9);  // S_p at the allowed speed equals the separation
                const double above =
                    protective_separation(lim.fraction * 1.001 * vr, lim.fraction * 1.001 * vm, p).s_p;
                CHECK(above > d);  // and any faster violates it
                ++checked;
            }
        }
    }
    CHECK(checked > 500);
}

TEST_CASE(max_speed_special_cases) {
    const SsmParams p = cell::guard_config(cell::budget()).ssm;
    // Too close even for a standing robot.
    SpeedLimit lim = max_speed_fraction(0.30, 1.0, 1.0, p);
    CHECK(!lim.feasible);
    CHECK_NEAR(lim.fraction, 0.0, 0.0);
    // Robot not moving at all: no speed limit from this point.
    lim = max_speed_fraction(1.0, 0.0, 0.0, p);
    CHECK(lim.feasible);
    CHECK(std::isinf(lim.fraction));
    // Bad input is treated as unsafe.
    lim = max_speed_fraction(std::numeric_limits<double>::quiet_NaN(), 1.0, 1.0, p);
    CHECK(!lim.feasible);
    lim = max_speed_fraction(1.0, std::numeric_limits<double>::quiet_NaN(), 1.0, p);
    CHECK(!lim.feasible);
    // Nobody around (infinite separation): no limit.
    lim = max_speed_fraction(std::numeric_limits<double>::infinity(), 1.0, 1.0, p);
    CHECK(lim.feasible);
    CHECK(std::isinf(lim.fraction));
}

TEST_CASE(max_speed_monotonic_in_separation) {
    const SsmParams p = cell::guard_config(cell::budget()).ssm;
    double prev = -1.0;
    for (double d = 0.0; d <= 4.0; d += 0.005) {
        const SpeedLimit lim = max_speed_fraction(d, 0.9, 1.0, p);
        const double f = lim.feasible ? lim.fraction : 0.0;
        CHECK(f >= prev - 1e-12);
        prev = f;
    }
}

TEST_CASE(params_validation) {
    SsmParams p;
    CHECK(ssm_params_valid(p));
    p.decel_mps2 = 0.0;
    CHECK(!ssm_params_valid(p));
    p = SsmParams{};
    p.reaction_time_s = -0.01;
    CHECK(!ssm_params_valid(p));
    p = SsmParams{};
    p.human_speed_hand_mps = 1.0;  // below the walking speed: rule derivation invalid
    CHECK(!ssm_params_valid(p));
    p = SsmParams{};
    p.intrusion_m = std::numeric_limits<double>::quiet_NaN();
    CHECK(!ssm_params_valid(p));
}
