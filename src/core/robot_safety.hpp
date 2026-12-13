// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: robot-side safety function of the simulated robot controller.
//
//  * Accepts guardian commands only while the information they carry is
//    fresh (CommandWatchdog). Stale information may only slow the robot down.
//  * Applies every speed change after the robot reaction time of the budget
//    (the controller does not react instantly).
//  * When the newest information becomes too old, it latches a fail-safe
//    stop. The latch is released after the command stream has been healthy
//    for a dwell time (or by an operator reset if auto-reset is off).
#pragma once

#include <cstdint>

#include "budget.hpp"
#include "motion.hpp"

namespace ms2mm {

struct RobotSafetyConfig {
    ReactionBudget budget;
    std::int64_t failsafe_dwell_ns = 1'000'000'000;
    bool failsafe_auto_reset = true;
};

struct RobotSafetyStats {
    std::uint32_t accepted = 0;
    std::uint32_t stale = 0;
    std::uint32_t failsafe_stops = 0;
    std::uint32_t overflows = 0;
};

class RobotSafety {
public:
    explicit RobotSafety(const RobotSafetyConfig& cfg) : cfg_(cfg), wd_(cfg.budget) {}

    // A guardian command (speed override 0..1) built from a sample taken at
    // sample_ns arrived at now_ns. Returns None if the information was fresh.
    BudgetEvent on_command(std::int64_t sample_ns, std::int64_t now_ns, double speed_fraction);

    // Call once per control tick. Returns the speed override target in effect.
    double tick(std::int64_t now_ns);

    void operator_reset() { operator_reset_ = true; }

    // True from the moment the information expired until the latch is released
    // (also during start-up, before the chain has proven itself).
    bool failsafe_latched() const { return latched_; }
    double target() const { return target_; }
    const RobotSafetyStats& stats() const { return stats_; }

private:
    void schedule(std::int64_t now_ns, double s);

    RobotSafetyConfig cfg_;
    CommandWatchdog wd_;
    DelayLine<double, 64> delay_;
    double target_ = 0.0;       // start stopped
    double last_scheduled_ = 0.0;
    bool latched_ = true;       // start-up: no information yet (not counted as an event)
    bool healthy_timing_ = false;
    std::int64_t healthy_since_ns_ = 0;
    bool operator_reset_ = false;
    RobotSafetyStats stats_;
};

}  // namespace ms2mm
