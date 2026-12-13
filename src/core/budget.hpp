// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the reaction-time budget and its runtime monitor.
//
// T_r in the separation equation is not a measurement here. It is a design
// budget made of three parts, each an upper bound:
//
//   detect  person moves -> a timestamped sample exists
//           (sampling period plus an allowance for sensor processing)
//   decide  sample timestamp -> command accepted by the robot
//           (scanner -> guardian -> robot software chain; monitored at runtime)
//   robot   robot controller reaction until braking begins
//           (simulated as a fixed delay in the cell simulator)
//
//   T_r = detect + decide + robot
//
// The runtime monitor keeps one invariant: the newest information the robot
// acts on is never older than detect + decide. If it is, the robot starts a
// fail-safe stop, which itself takes effect within the robot part of the
// budget, so the total reaction never exceeds T_r even when software is late.
#pragma once

#include <cstdint>

namespace ms2mm {

struct ReactionBudget {
    std::int64_t sample_period_ns = 10'000'000;  // 100 Hz sampling
    std::int64_t detect_ns = 20'000'000;
    std::int64_t decide_ns = 10'000'000;
    std::int64_t robot_ns = 90'000'000;

    constexpr std::int64_t total_ns() const { return detect_ns + decide_ns + robot_ns; }
    constexpr std::int64_t info_age_limit_ns() const { return detect_ns + decide_ns; }
    double total_s() const { return static_cast<double>(total_ns()) * 1e-9; }
};

// All parts positive, and sampling fast enough to fit the detect budget.
bool budget_valid(const ReactionBudget& b);

enum class BudgetEvent : unsigned char {
    None,          // within budget
    SampleGap,     // samples further apart than the detect budget (or not increasing)
    LateDecision,  // guardian decided after the decide budget had run out
    StaleCommand,  // robot received a command older than the decide budget
    InfoExpired,   // robot's newest information is older than detect + decide
};

const char* to_string(BudgetEvent e);

// Guardian side: is the new sample close enough to the previous one?
BudgetEvent check_sample_gap(const ReactionBudget& b, std::int64_t prev_sample_ns,
                             std::int64_t sample_ns);

// Guardian side: is the decision still within the decide budget?
BudgetEvent check_decision_age(const ReactionBudget& b, std::int64_t sample_ns,
                               std::int64_t now_ns);

// Robot side: freshness of the information carried by guardian commands.
class CommandWatchdog {
public:
    explicit CommandWatchdog(const ReactionBudget& b) : b_(b) {}

    // A command built from a sample taken at sample_ns arrives at now_ns.
    // Returns None when it is fresh (and records it), StaleCommand otherwise.
    BudgetEvent on_command(std::int64_t sample_ns, std::int64_t now_ns);

    // True when no fresh information is held (also before the first command).
    bool expired(std::int64_t now_ns) const;

    bool has_info() const { return have_; }
    std::int64_t newest_sample_ns() const { return newest_; }
    void reset() { have_ = false; newest_ = 0; }

private:
    ReactionBudget b_;
    bool have_ = false;
    std::int64_t newest_ = 0;
};

}  // namespace ms2mm
