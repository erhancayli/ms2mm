// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "robot_safety.hpp"

#include <algorithm>

namespace ms2mm {

void RobotSafety::schedule(std::int64_t now_ns, double s) {
    if (!delay_.push(now_ns + cfg_.budget.robot_ns, s)) {
        // Cannot keep the order of events any more: stop now and latch.
        delay_.clear();
        target_ = 0.0;
        last_scheduled_ = 0.0;
        if (!latched_) {
            latched_ = true;
            healthy_timing_ = false;
            ++stats_.failsafe_stops;
        }
        ++stats_.overflows;
        return;
    }
    last_scheduled_ = s;
}

BudgetEvent RobotSafety::on_command(std::int64_t sample_ns, std::int64_t now_ns,
                                    double speed_fraction) {
    double s = speed_fraction;
    if (!(s >= 0.0)) {
        s = 0.0;  // NaN or negative
    }
    s = std::min(s, 1.0);

    if (wd_.on_command(sample_ns, now_ns) == BudgetEvent::None) {
        ++stats_.accepted;
        if (!latched_) {
            schedule(now_ns, s);
        }
        return BudgetEvent::None;
    }
    ++stats_.stale;
    if (!latched_ && s < last_scheduled_) {
        schedule(now_ns, s);  // old information may still slow the robot down
    }
    return BudgetEvent::StaleCommand;
}

double RobotSafety::tick(std::int64_t now_ns) {
    if (!latched_ && wd_.expired(now_ns)) {
        latched_ = true;
        healthy_timing_ = false;
        ++stats_.failsafe_stops;
        schedule(now_ns, 0.0);
    }
    if (latched_) {
        if (!wd_.expired(now_ns)) {
            if (!healthy_timing_) {
                healthy_timing_ = true;
                healthy_since_ns_ = now_ns;
            }
            const bool dwell_done = now_ns - healthy_since_ns_ >= cfg_.failsafe_dwell_ns;
            if (dwell_done && (cfg_.failsafe_auto_reset || operator_reset_)) {
                latched_ = false;
                operator_reset_ = false;
            }
        } else {
            healthy_timing_ = false;
        }
    }
    double next = 0.0;
    if (delay_.pop_due(now_ns, next)) {
        target_ = next;
    }
    return target_;
}

}  // namespace ms2mm
