// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "cell_layout.hpp"

#include <cmath>
#include <cstring>

namespace ms2mm::cell {

ArmGeometry arm() {
    ArmGeometry g;
    g.base = Vec2{0.0, 0.0};
    g.l1 = 0.55;
    g.l2 = 0.45;
    g.link_radius = 0.06;
    return g;
}

Vec2 pick_point() { return Vec2{0.80, -0.25}; }

Vec2 pallet_slot(int i) {
    // 3 x 2 grid in front of the robot, on the operator side. The far row is
    // filled first, so the robot never reaches over boxes it already placed.
    static constexpr double kX[3] = {-0.10, 0.10, 0.30};
    static constexpr double kY[2] = {0.82, 0.62};
    if (i < 0 || i >= kPalletSlots) {
        i = 0;
    }
    return Vec2{kX[i % 3], kY[i / 3]};
}

Vec2 person_home() { return Vec2{0.10, 3.20}; }

namespace {
BudgetProfile g_profile = BudgetProfile::RealTime;  // set once at process start
}

void set_budget_profile(BudgetProfile p) {
    g_profile = p == BudgetProfile::DesktopVm ? BudgetProfile::DesktopVm : BudgetProfile::RealTime;
}

BudgetProfile budget_profile() { return g_profile; }

const char* profile_name(BudgetProfile p) {
    return p == BudgetProfile::DesktopVm ? "desktop-vm" : "real-time";
}

ReactionBudget budget(BudgetProfile p) {
    ReactionBudget b;
    b.sample_period_ns = 10'000'000;  // 100 Hz
    b.robot_ns = 90'000'000;          // controller reaction (simulated)
    if (p == BudgetProfile::DesktopVm) {
        b.detect_ns = 50'000'000;     // one period + 40 ms allowance
        b.decide_ns = 40'000'000;     // scanner -> guardian -> robot
    } else {
        b.detect_ns = 20'000'000;     // one period + 10 ms sensor allowance
        b.decide_ns = 10'000'000;     // scanner -> guardian -> robot
    }
    return b;
}

ReactionBudget budget() { return budget(g_profile); }

GuardConfig guard_config(const ReactionBudget& b) {
    GuardConfig g;
    g.ssm.reaction_time_s = b.total_s();
    g.ssm.decel_mps2 = 2.0;
    g.ssm.intrusion_m = 0.20;
    g.ssm.human_uncert_m = 0.10;
    g.ssm.robot_uncert_m = 0.03;
    g.ssm.approach_rule = true;
    // Warning margin: how much the separation can shrink before a new speed
    // command takes effect, (walking speed + peak robot speed) * T_r, rounded
    // up to 5 cm. Another place where every millisecond costs millimetres.
    const double shrink = (g.ssm.human_speed_walk_mps + kPeakSpeed) * g.ssm.reaction_time_s;
    g.warning_margin_m = std::ceil(shrink / 0.05 - 1e-9) * 0.05;
    g.min_speed_fraction = 0.05;
    g.restart_hysteresis_m = 0.10;
    g.restart_speed_fraction = 0.20;
    g.restart_dwell_ns = 500'000'000;
    g.failsafe_dwell_ns = 1'000'000'000;
    g.failsafe_auto_reset = true;
    return g;
}

GovernorLimits governor(const GuardConfig& g) {
    GovernorLimits lim;
    lim.decel_mps2 = g.ssm.decel_mps2;
    lim.accel_mps2 = 1.0;
    return lim;
}

SsmParams worked_example_params() {
    SsmParams p;
    p.reaction_time_s = 0.2;
    p.decel_mps2 = 2.0;
    p.intrusion_m = 0.33;  // the source gives only the sum C + Z_d + Z_r
    p.human_uncert_m = 0.0;
    p.robot_uncert_m = 0.0;
    p.approach_rule = false;
    p.human_speed_fixed_mps = 1.6;
    return p;
}

namespace {

// Operator walks in to swap the full pallet, works there, and leaves.
// At the pallet the person is inside the robot's reach (far row), so the
// robot must stop.
const PersonStep kPalletChange[] = {
    {{0.10, 3.20}, 0.0, 0.5},  // start outside (speed 0 = place there)
    {{0.10, 1.02}, 1.2, 5.0},  // walk to the pallet, work for 5 s
    {{0.10, 3.20}, 1.2, 0.0},  // leave
};

// A visitor stops to watch from a moderate distance: the robot keeps
// working, but slows down whenever it moves toward the visitor.
const PersonStep kObserver[] = {
    {{0.10, 3.20}, 0.0, 0.5},
    {{0.10, 2.45}, 1.0, 10.0},
    {{0.10, 3.20}, 1.0, 0.0},
};

// Someone walks past the cell at a distance.
const PersonStep kWalkBy[] = {
    {{-2.60, 2.20}, 0.0, 0.5},
    {{2.60, 2.20}, 1.0, 0.0},
};

// Fast, direct approach toward the working robot.
const PersonStep kFastApproach[] = {
    {{1.70, 2.70}, 0.0, 0.5},
    {{0.55, 0.80}, 1.6, 2.0},
    {{1.70, 2.70}, 1.2, 0.0},
};

const Scenario kScenarios[] = {
    {"pallet-change", "Operator swaps the pallet", kPalletChange,
     static_cast<int>(sizeof kPalletChange / sizeof kPalletChange[0])},
    {"observer", "Visitor watches from nearby", kObserver,
     static_cast<int>(sizeof kObserver / sizeof kObserver[0])},
    {"walk-by", "Person walks past the cell", kWalkBy,
     static_cast<int>(sizeof kWalkBy / sizeof kWalkBy[0])},
    {"fast-approach", "Fast approach toward the robot", kFastApproach,
     static_cast<int>(sizeof kFastApproach / sizeof kFastApproach[0])},
};

}  // namespace

int scenario_count() { return static_cast<int>(sizeof kScenarios / sizeof kScenarios[0]); }

const Scenario& scenario(int i) {
    if (i < 0 || i >= scenario_count()) {
        i = 0;
    }
    return kScenarios[i];
}

const Scenario* find_scenario(const char* id) {
    if (id == nullptr) {
        return nullptr;
    }
    for (int i = 0; i < scenario_count(); ++i) {
        if (std::strcmp(kScenarios[i].id, id) == 0) {
            return &kScenarios[i];
        }
    }
    return nullptr;
}

}  // namespace ms2mm::cell
