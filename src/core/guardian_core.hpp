// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: everything the guardian process computes, without OS code:
// budget checks on the incoming samples, the cell observation and the
// decision logic. The QNX guardian process wraps this with message passing.
#pragma once

#include <cstdint>

#include "arm.hpp"
#include "budget.hpp"
#include "cell.hpp"
#include "guard_logic.hpp"

namespace ms2mm {

struct GuardianConfig {
    ReactionBudget budget;
    GuardConfig guard;  // guard.ssm.reaction_time_s should equal budget.total_s()
    ArmGeometry arm;
    double person_radius_m = 0.25;
};

struct RobotSnapshot {
    bool valid = false;   // false: no fresh robot state available
    JointPos q;
    JointVel dq_actual;
    JointVel dq_nominal;  // where the robot is heading, at 100 % override
};

struct GuardianResult {
    GuardDecision decision;
    BudgetEvent budget_event = BudgetEvent::None;
    std::int64_t sample_ns = 0;  // the sample this decision is based on
    CellObservation obs;
};

struct GuardianStats {
    std::uint64_t samples = 0;
    std::uint32_t sample_gaps = 0;
    std::uint32_t late_decisions = 0;
    std::uint32_t silent_sensor = 0;
    std::uint32_t robot_state_missing = 0;
};

class GuardianCore {
public:
    explicit GuardianCore(const GuardianConfig& cfg) : cfg_(cfg), logic_(cfg.guard) {}

    // A new person sample (taken at sample_ns) arrived; now_ns is the
    // decision time. person_present = false means nobody is in the field.
    GuardianResult on_sample(std::int64_t sample_ns, bool person_present, Vec2 person,
                             const RobotSnapshot& robot, std::int64_t now_ns);

    // Periodic check while no sample arrives. Returns true (and a fail-safe
    // decision in out) if the sensor has been silent longer than the budget.
    bool on_tick(std::int64_t now_ns, const RobotSnapshot& robot, GuardianResult& out);

    void operator_reset() { logic_.operator_reset(); }
    const GuardianStats& stats() const { return stats_; }
    const GuardStats& guard_stats() const { return logic_.stats(); }
    const GuardianConfig& config() const { return cfg_; }

private:
    GuardianConfig cfg_;
    GuardLogic logic_;
    GuardianStats stats_;
    bool have_prev_ = false;
    std::int64_t prev_sample_ns_ = 0;
    bool silent_ = false;
    bool last_present_ = false;
    Vec2 last_person_;
};

}  // namespace ms2mm
