// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: layout and design values of the simulated palletizing cell, and the
// scripted person scenarios used by the demo and by the tests.
//
// All values are illustrative design inputs for a simulation. They are not
// measurements and not values for a real installation; a real cell needs
// values measured and validated under the applicable standards by qualified
// people.
//
// Coordinates: metres, robot base at the origin, +y toward the operator side.
#pragma once

#include "arm.hpp"
#include "budget.hpp"
#include "guard_logic.hpp"
#include "motion.hpp"
#include "person.hpp"

namespace ms2mm::cell {

inline constexpr double kPersonRadius = 0.25;  // m, body footprint from above
inline constexpr double kPeakSpeed = 1.0;      // m/s, fastest robot point at 100 %
inline constexpr double kDwell = 0.30;         // s, grip / release time
inline constexpr double kSensorNoise = 0.05;   // m, simulated noise radius (< Z_d)
inline constexpr int kPalletSlots = 6;

ArmGeometry arm();
Vec2 pick_point();                 // conveyor
Vec2 pallet_slot(int i);           // 0 .. kPalletSlots-1
Vec2 person_home();                // outside the cell

// Budget profiles. The budget is a design value chosen for the platform the
// guardian runs on: the faster and more predictable the platform, the smaller
// the budget can be, and every millisecond saved is a smaller protective
// distance.
//  * RealTime (default): detect 20 ms + decide 10 ms + robot 90 ms = 120 ms,
//    for a dedicated real-time target. For scale, NIST measured 0.113 s
//    (+0.019 s at 0.999 confidence) for the reaction time of its own test
//    robot (Marvel & Norcross 2017).
//  * DesktopVm: detect 50 ms + decide 40 ms + robot 90 ms = 180 ms, for a
//    general-purpose desktop computer running the target in a virtual
//    machine, where the host can pause the whole guest now and then. The
//    larger budget makes the protective distance larger: the price of a less
//    predictable platform, paid in millimetres.
// A process reads the profile once at start (ms2mm supervisor --vm sets it
// for all roles); the default is RealTime.
enum class BudgetProfile : unsigned { RealTime = 0, DesktopVm = 1 };
void set_budget_profile(BudgetProfile p);
BudgetProfile budget_profile();
const char* profile_name(BudgetProfile p);
ReactionBudget budget();                   // of the current profile
ReactionBudget budget(BudgetProfile p);

// Guardian settings with T_r taken from the budget.
GuardConfig guard_config(const ReactionBudget& b);

// Speed governor limits (braking equals the deceleration a of the equation).
GovernorLimits governor(const GuardConfig& g);

// The worked example of Wang et al. (arXiv:2607.22877v5, Sec. 4.1): T_r = 0.2 s,
// a = 2.0 m/s^2, C + Z_d + Z_r = 0.33 m; with v_h = 1.6 m/s and v_r = 1.0 m/s
// it gives S_p = 1.90 m.
SsmParams worked_example_params();

struct Scenario {
    const char* id;
    const char* title;
    const PersonStep* steps;
    int n_steps;
};

int scenario_count();
const Scenario& scenario(int i);
const Scenario* find_scenario(const char* id);

}  // namespace ms2mm::cell
