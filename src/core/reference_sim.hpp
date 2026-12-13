// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: single-process reference model of the whole loop
//   person -> scanner (100 Hz, noise) -> guardian -> robot safety
//   -> reaction delay -> speed governor -> trajectory
// with deterministic timing and fault injection. The distributed QNX
// processes implement the same chain with real message passing, and the QNX
// robot process uses the same CellPlant; this model is the yardstick for the
// tests ("no contact while moving").
#pragma once

#include <cstdint>

#include "budget.hpp"
#include "cell_layout.hpp"
#include "guardian_core.hpp"
#include "motion.hpp"
#include "person.hpp"
#include "plant.hpp"
#include "robot_safety.hpp"

namespace ms2mm {

struct SimConfig {
    ReactionBudget budget = cell::budget();
    GuardConfig guard = cell::guard_config(cell::budget());
    PlantConfig plant = default_plant_config();
    double sensor_noise_m = cell::kSensorNoise;
    std::int64_t robot_tick_ns = 2'000'000;   // 500 Hz plant
    std::uint64_t seed = 12345;

    // Faults and test switches.
    std::int64_t chain_latency_ns = 1'000'000;  // sample -> command arrives at the robot
    std::int64_t outage_from_ns = -1;           // guardian silent in [from, to)
    std::int64_t outage_to_ns = -1;
    bool safety_enabled = true;                 // false: robot ignores safety (negative control)
};

struct SimMetrics {
    int placements = 0;
    std::int64_t time_in_zone_ns[4] = {0, 0, 0, 0};  // indexed by Zone
    int contact_ticks_moving = 0;     // overlap while the robot still moves
    double max_speed_in_contact = 0.0;
    double min_true_clearance_m = 1e9;
    std::uint32_t protective_stops = 0;
    std::uint32_t guardian_failsafe = 0;
    std::uint32_t robot_failsafe = 0;
    std::uint32_t stale_commands = 0;
};

// One row per robot tick, for debugging and documentation plots of the model.
struct SimTraceRow {
    std::int64_t t_ns = 0;
    Zone zone = Zone::FailSafe;
    double speed_fraction = 0.0;  // actual override
    double target = 0.0;          // override target in effect
    double allowed = 0.0;         // guardian: what the separation allows
    double clearance_m = 0.0;     // guardian: smallest measured clearance
    double required_m = 0.0;      // guardian: S_p of the critical point
    double v_dir = 0.0;           // guardian: directed speed of the critical point
    double true_clearance_m = 0.0;
    Vec2 person;
};

using SimTraceFn = void (*)(const SimTraceRow& row, void* user);

class ReferenceSim {
public:
    explicit ReferenceSim(const SimConfig& cfg);

    bool ok() const { return ok_; }
    void set_trace(SimTraceFn fn, void* user) { trace_ = fn; trace_user_ = user; }
    void play(const PersonStep* steps, int n) { plant_.person().play(steps, n); }
    void place_person(Vec2 p) { plant_.person().teleport(p); }
    void run_for(std::int64_t duration_ns);

    std::int64_t now_ns() const { return now_; }
    Zone zone() const { return last_.decision.zone; }
    double speed_fraction() const { return plant_.speed_fraction(); }
    const SimMetrics& metrics() const { return m_; }
    const PersonModel& person() const { return plant_.person(); }

private:
    struct InFlight {
        std::int64_t sample_ns = 0;
        double speed = 0.0;
    };

    void tick();

    SimConfig cfg_;
    bool ok_ = false;
    CellPlant plant_;
    GuardianCore guardian_;
    RobotSafety safety_;
    Rng rng_;
    DelayLine<InFlight, 32> wire_;  // commands travelling to the robot
    GuardianResult last_;
    std::int64_t now_ = 0;
    std::int64_t next_sample_ns_ = 0;
    SimMetrics m_;
    SimTraceFn trace_ = nullptr;
    void* trace_user_ = nullptr;
};

}  // namespace ms2mm
