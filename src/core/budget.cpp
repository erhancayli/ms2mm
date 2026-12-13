// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "budget.hpp"

namespace ms2mm {

bool budget_valid(const ReactionBudget& b) {
    return b.sample_period_ns > 0 && b.detect_ns > 0 && b.decide_ns > 0 && b.robot_ns > 0 &&
           b.sample_period_ns <= b.detect_ns;
}

const char* to_string(BudgetEvent e) {
    switch (e) {
        case BudgetEvent::None: return "ok";
        case BudgetEvent::SampleGap: return "sample gap";
        case BudgetEvent::LateDecision: return "late decision";
        case BudgetEvent::StaleCommand: return "stale command";
        case BudgetEvent::InfoExpired: return "information expired";
    }
    return "?";
}

BudgetEvent check_sample_gap(const ReactionBudget& b, std::int64_t prev_sample_ns,
                             std::int64_t sample_ns) {
    const std::int64_t gap = sample_ns - prev_sample_ns;
    if (gap <= 0 || gap > b.detect_ns) {
        return BudgetEvent::SampleGap;
    }
    return BudgetEvent::None;
}

BudgetEvent check_decision_age(const ReactionBudget& b, std::int64_t sample_ns,
                               std::int64_t now_ns) {
    const std::int64_t age = now_ns - sample_ns;
    if (age < 0 || age > b.decide_ns) {
        return BudgetEvent::LateDecision;  // a negative age means broken timestamps
    }
    return BudgetEvent::None;
}

BudgetEvent CommandWatchdog::on_command(std::int64_t sample_ns, std::int64_t now_ns) {
    const std::int64_t age = now_ns - sample_ns;
    if (age < 0 || age > b_.decide_ns) {
        return BudgetEvent::StaleCommand;
    }
    if (!have_ || sample_ns > newest_) {
        newest_ = sample_ns;
    }
    have_ = true;
    return BudgetEvent::None;
}

bool CommandWatchdog::expired(std::int64_t now_ns) const {
    if (!have_) {
        return true;
    }
    return now_ns - newest_ > b_.info_age_limit_ns();
}

}  // namespace ms2mm
