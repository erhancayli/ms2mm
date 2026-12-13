// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the guardian's decision logic, free of any operating-system code.
//
// Every cycle the guardian receives the latest person sample and robot state,
// evaluates each candidate robot point, and decides:
//
//   Green     full speed
//   Yellow    speed scaled down so the robot can still stop in time
//   Red       protective stop (separation too small, or the allowed speed is
//             too low to be useful); automatic restart with hysteresis
//   FailSafe  the reaction budget was not kept (or start-up); restart only
//             after the chain has been healthy for a dwell time
//
// Speed scaling follows the "largest speed that still satisfies S_p <= d"
// idea found in the literature (e.g. Pupa et al. 2021), with a warning margin
// so the robot slows down before it has to stop.
#pragma once

#include <cstdint>

#include "ssm.hpp"

namespace ms2mm {

enum class Zone : unsigned char { Green, Yellow, Red, FailSafe };
enum class StopCause : unsigned char { None, Startup, Separation, SpeedFloor, Budget };

const char* to_string(Zone z);
const char* to_string(StopCause c);

struct GuardConfig {
    SsmParams ssm;
    double warning_margin_m = 0.25;       // slow down this far before the limit
    double min_speed_fraction = 0.05;     // below this, stop instead of crawling
    double restart_hysteresis_m = 0.10;   // extra clearance needed to restart
    double restart_speed_fraction = 0.20; // restart only if at least this is allowed
    std::int64_t restart_dwell_ns = 500'000'000;   // restart condition must hold this long
    std::int64_t failsafe_dwell_ns = 1'000'000'000; // healthy time before leaving fail-safe
    bool failsafe_auto_reset = true;      // false: an operator reset is required
};

// One candidate point on the robot, evaluated against the person.
struct PointObservation {
    int link = 0;               // 0: base-elbow, 1: elbow-tool
    double t = 0.0;             // position along the link (0..1)
    double clearance_m = 0.0;   // robot surface to person surface (negative = overlap)
    double v_dir_actual = 0.0;  // m/s toward the person, actual (>= 0)
    double v_dir_nominal = 0.0; // m/s toward the person at 100 % speed override (>= 0)
};

struct GuardInput {
    std::int64_t now_ns = 0;
    bool budget_ok = true;
    bool person_present = false;
    double v_max_actual = 0.0;   // fastest robot point, actual, m/s
    double v_max_nominal = 0.0;  // fastest robot point at 100 % override, m/s
    const PointObservation* points = nullptr;
    int n_points = 0;
};

struct GuardDecision {
    Zone zone = Zone::FailSafe;
    StopCause cause = StopCause::Startup;
    double speed_fraction = 0.0;    // command for the robot, 0..1
    double allowed_fraction = 0.0;  // what the separation alone would allow, 0..1
    double min_clearance_m = 0.0;   // smallest clearance (infinity without a person)
    int critical = -1;              // index of the point with the least margin
    SsmBreakdown required;          // S_p at the actual speed of the critical point
    bool violation = false;         // some point is closer than its S_p right now
};

struct GuardStats {
    std::uint32_t protective_stops = 0;
    std::uint32_t failsafe_stops = 0;
    std::uint32_t restarts = 0;
};

class GuardLogic {
public:
    explicit GuardLogic(const GuardConfig& cfg = GuardConfig{}) : cfg_(cfg) {}

    GuardDecision step(const GuardInput& in);

    // Operator acknowledgement for a latched fail-safe stop
    // (only needed when failsafe_auto_reset is false).
    void operator_reset() { operator_reset_ = true; }

    bool running() const { return state_ == State::Running; }
    const GuardConfig& config() const { return cfg_; }
    const GuardStats& stats() const { return stats_; }

private:
    enum class State : unsigned char { Running, ProtectiveStop, FailSafe };

    void enter_protective(StopCause cause);
    void enter_failsafe();

    GuardConfig cfg_;
    State state_ = State::FailSafe;
    StopCause cause_ = StopCause::Startup;
    bool restart_timing_ = false;
    std::int64_t restart_since_ns_ = 0;
    bool healthy_timing_ = false;
    std::int64_t healthy_since_ns_ = 0;
    bool operator_reset_ = false;
    GuardStats stats_;
};

}  // namespace ms2mm
