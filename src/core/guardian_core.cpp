// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "guardian_core.hpp"

namespace ms2mm {

GuardianResult GuardianCore::on_sample(std::int64_t sample_ns, bool person_present, Vec2 person,
                                       const RobotSnapshot& robot, std::int64_t now_ns) {
    GuardianResult r;
    r.sample_ns = sample_ns;
    ++stats_.samples;

    BudgetEvent ev = BudgetEvent::None;
    if (have_prev_ && !silent_) {
        ev = check_sample_gap(cfg_.budget, prev_sample_ns_, sample_ns);
        if (ev != BudgetEvent::None) {
            ++stats_.sample_gaps;
        }
    }
    silent_ = false;  // a silence was already reported by on_tick
    have_prev_ = true;
    prev_sample_ns_ = sample_ns;
    last_present_ = person_present;
    last_person_ = person;

    const BudgetEvent age = check_decision_age(cfg_.budget, sample_ns, now_ns);
    if (age != BudgetEvent::None) {
        ++stats_.late_decisions;
        if (ev == BudgetEvent::None) {
            ev = age;
        }
    }
    if (!robot.valid) {
        ++stats_.robot_state_missing;
    }
    r.budget_event = ev;

    r.obs = observe(cfg_.arm, robot.q, robot.dq_actual, robot.dq_nominal, person,
                    cfg_.person_radius_m);
    const bool budget_ok = ev == BudgetEvent::None && robot.valid;
    const GuardInput in = make_guard_input(r.obs, now_ns, budget_ok, person_present);
    r.decision = logic_.step(in);
    return r;
}

bool GuardianCore::on_tick(std::int64_t now_ns, const RobotSnapshot& robot, GuardianResult& out) {
    if (!have_prev_ || now_ns - prev_sample_ns_ <= cfg_.budget.detect_ns) {
        return false;
    }
    if (!silent_) {
        ++stats_.silent_sensor;
        silent_ = true;
    }
    out = GuardianResult{};
    out.sample_ns = prev_sample_ns_;
    out.budget_event = BudgetEvent::SampleGap;
    out.obs = observe(cfg_.arm, robot.q, robot.dq_actual, robot.dq_nominal, last_person_,
                      cfg_.person_radius_m);
    const GuardInput in = make_guard_input(out.obs, now_ns, false, last_present_);
    out.decision = logic_.step(in);
    return true;
}

}  // namespace ms2mm
