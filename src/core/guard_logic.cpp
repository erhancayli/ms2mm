// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "guard_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ms2mm {

const char* to_string(Zone z) {
    switch (z) {
        case Zone::Green: return "green";
        case Zone::Yellow: return "yellow";
        case Zone::Red: return "red";
        case Zone::FailSafe: return "fail-safe";
    }
    return "?";
}

const char* to_string(StopCause c) {
    switch (c) {
        case StopCause::None: return "none";
        case StopCause::Startup: return "start-up";
        case StopCause::Separation: return "separation";
        case StopCause::SpeedFloor: return "speed floor";
        case StopCause::Budget: return "reaction budget";
    }
    return "?";
}

namespace {

// A limit as a usable fraction: infeasible counts as zero, no limit as one.
double usable_fraction(const SpeedLimit& lim) {
    if (!lim.feasible) {
        return 0.0;
    }
    return std::min(1.0, lim.fraction);
}

}  // namespace

void GuardLogic::enter_protective(StopCause cause) {
    state_ = State::ProtectiveStop;
    cause_ = cause;
    restart_timing_ = false;
    ++stats_.protective_stops;
}

void GuardLogic::enter_failsafe() {
    state_ = State::FailSafe;
    cause_ = StopCause::Budget;
    healthy_timing_ = false;
    operator_reset_ = false;
    ++stats_.failsafe_stops;
}

GuardDecision GuardLogic::step(const GuardInput& in) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    GuardDecision out;

    // ---- 1. Separation assessment (independent of the state) -------------
    double allowed = 1.0;          // speed the separation allows now
    double restart_allowed = 1.0;  // same, with the restart hysteresis
    bool violation = false;
    double min_clearance = kInf;
    int critical = -1;
    double critical_margin = kInf;
    SsmBreakdown critical_required = protective_separation(0.0, 0.0, cfg_.ssm);

    if (in.person_present) {
        if (in.points == nullptr || in.n_points <= 0) {
            violation = true;  // a person without geometry: assume the worst
            allowed = 0.0;
            restart_allowed = 0.0;
        }
        for (int i = 0; in.points != nullptr && i < in.n_points; ++i) {
            const PointObservation& pt = in.points[i];
            const SsmBreakdown req = protective_separation(pt.v_dir_actual, in.v_max_actual, cfg_.ssm);
            const double margin = pt.clearance_m - req.s_p;
            if (!(margin >= 0.0)) {
                violation = true;  // also catches NaN
            }
            if (critical < 0 || !(margin >= critical_margin)) {
                critical = i;
                critical_margin = margin;
                critical_required = req;
            }
            if (!(pt.clearance_m >= min_clearance)) {
                min_clearance = pt.clearance_m;
            }
            const SpeedLimit lim = max_speed_fraction(pt.clearance_m - cfg_.warning_margin_m,
                                                      pt.v_dir_nominal, in.v_max_nominal, cfg_.ssm);
            allowed = std::min(allowed, usable_fraction(lim));
            const SpeedLimit rl = max_speed_fraction(
                pt.clearance_m - cfg_.warning_margin_m - cfg_.restart_hysteresis_m, pt.v_dir_nominal,
                in.v_max_nominal, cfg_.ssm);
            restart_allowed = std::min(restart_allowed, usable_fraction(rl));
        }
    }

    const bool restart_ok = !violation && restart_allowed >= cfg_.restart_speed_fraction;

    // ---- 2. State machine ---------------------------------------------------
    switch (state_) {
        case State::Running:
            if (!in.budget_ok) {
                enter_failsafe();
            } else if (violation) {
                enter_protective(StopCause::Separation);
            } else if (allowed < cfg_.min_speed_fraction) {
                enter_protective(StopCause::SpeedFloor);
            }
            break;

        case State::ProtectiveStop:
            if (!in.budget_ok) {
                enter_failsafe();
            } else if (restart_ok) {
                if (!restart_timing_) {
                    restart_timing_ = true;
                    restart_since_ns_ = in.now_ns;
                }
                if (in.now_ns - restart_since_ns_ >= cfg_.restart_dwell_ns) {
                    state_ = State::Running;
                    cause_ = StopCause::None;
                    ++stats_.restarts;
                }
            } else {
                restart_timing_ = false;
            }
            break;

        case State::FailSafe:
            if (!in.budget_ok) {
                healthy_timing_ = false;
            } else {
                if (!healthy_timing_) {
                    healthy_timing_ = true;
                    healthy_since_ns_ = in.now_ns;
                }
                const bool dwell_done = in.now_ns - healthy_since_ns_ >= cfg_.failsafe_dwell_ns;
                const bool released = cfg_.failsafe_auto_reset ? dwell_done
                                                               : (dwell_done && operator_reset_);
                if (released) {
                    operator_reset_ = false;
                    if (restart_ok) {
                        state_ = State::Running;
                        cause_ = StopCause::None;
                        ++stats_.restarts;
                    } else {
                        state_ = State::ProtectiveStop;  // budget fine, person too close
                        cause_ = StopCause::Separation;
                        restart_timing_ = false;
                    }
                }
            }
            break;
    }

    // ---- 3. Output ------------------------------------------------------------
    out.allowed_fraction = std::clamp(allowed, 0.0, 1.0);
    out.min_clearance_m = min_clearance;
    out.critical = critical;
    out.required = critical_required;
    out.violation = violation;
    out.cause = cause_;
    switch (state_) {
        case State::Running:
            out.speed_fraction = out.allowed_fraction;
            out.zone = out.speed_fraction >= 1.0 ? Zone::Green : Zone::Yellow;
            break;
        case State::ProtectiveStop:
            out.speed_fraction = 0.0;
            out.zone = Zone::Red;
            break;
        case State::FailSafe:
            out.speed_fraction = 0.0;
            out.zone = Zone::FailSafe;
            break;
    }
    return out;
}

}  // namespace ms2mm
