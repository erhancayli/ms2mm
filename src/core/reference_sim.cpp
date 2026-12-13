// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "reference_sim.hpp"

#include <algorithm>

namespace ms2mm {

ReferenceSim::ReferenceSim(const SimConfig& cfg)
    : cfg_(cfg),
      plant_(cfg.plant),
      guardian_(GuardianConfig{cfg.budget, cfg.guard, cfg.plant.arm, cfg.plant.person_radius_m}),
      safety_(RobotSafetyConfig{cfg.budget, cfg.guard.failsafe_dwell_ns,
                                cfg.guard.failsafe_auto_reset}),
      rng_(cfg.seed) {
    ok_ = budget_valid(cfg_.budget) && ssm_params_valid(cfg_.guard.ssm) && cfg_.robot_tick_ns > 0 &&
          cfg_.budget.sample_period_ns % cfg_.robot_tick_ns == 0 && plant_.ok();
}

void ReferenceSim::run_for(std::int64_t duration_ns) {
    if (!ok_) {
        return;
    }
    const std::int64_t end = now_ + duration_ns;
    while (now_ < end) {
        tick();
    }
}

void ReferenceSim::tick() {
    const double dt = static_cast<double>(cfg_.robot_tick_ns) * 1e-9;
    now_ += cfg_.robot_tick_ns;

    plant_.step_person(dt);

    // Robot state as the robot publishes it at this instant.
    RobotSnapshot snap;
    snap.valid = true;
    snap.q = plant_.q();
    snap.dq_nominal = plant_.dq_nominal();
    snap.dq_actual = plant_.dq_actual();

    const bool outage = now_ >= cfg_.outage_from_ns && now_ < cfg_.outage_to_ns;

    // Scanner and guardian, once per sample period.
    while (now_ >= next_sample_ns_) {
        const std::int64_t sample_ns = next_sample_ns_;
        next_sample_ns_ += cfg_.budget.sample_period_ns;
        if (!cfg_.safety_enabled || outage) {
            continue;
        }
        const Vec2 measured = plant_.person().position() + random_in_disc(rng_, cfg_.sensor_noise_m);
        const std::int64_t decided_ns = sample_ns + cfg_.chain_latency_ns / 2;
        last_ = guardian_.on_sample(sample_ns, true, measured, snap, decided_ns);
        if (!wire_.push(sample_ns + cfg_.chain_latency_ns,
                        InFlight{sample_ns, last_.decision.speed_fraction})) {
            wire_.clear();  // drop: the robot's watchdog will notice the silence
        }
    }
    if (cfg_.safety_enabled && !outage) {
        GuardianResult silent;
        if (guardian_.on_tick(now_, snap, silent)) {
            last_ = silent;
        }
    }

    // Robot controller: incoming command, safety function, reaction delay.
    InFlight cmd;
    if (wire_.pop_due(now_, cmd)) {
        safety_.on_command(cmd.sample_ns, now_, cmd.speed);
    }
    const double target = cfg_.safety_enabled ? safety_.tick(now_) : 1.0;
    plant_.step_robot(dt, target);

    // Metrics.
    m_.placements = plant_.placements();
    m_.contact_ticks_moving = plant_.contact_ticks_moving();
    m_.max_speed_in_contact = plant_.max_speed_in_contact();
    m_.min_true_clearance_m = plant_.min_true_clearance_m();
    Zone z = last_.decision.zone;
    if (cfg_.safety_enabled && safety_.failsafe_latched()) {
        z = Zone::FailSafe;
    }
    m_.time_in_zone_ns[static_cast<int>(z)] += cfg_.robot_tick_ns;
    m_.protective_stops = guardian_.guard_stats().protective_stops;
    m_.guardian_failsafe = guardian_.guard_stats().failsafe_stops;
    m_.robot_failsafe = safety_.stats().failsafe_stops;
    m_.stale_commands = safety_.stats().stale;

    if (trace_ != nullptr) {
        SimTraceRow row;
        row.t_ns = now_;
        row.zone = z;
        row.speed_fraction = plant_.speed_fraction();
        row.target = target;
        row.allowed = last_.decision.allowed_fraction;
        row.clearance_m = last_.decision.min_clearance_m;
        row.required_m = last_.decision.required.s_p;
        const int c = last_.decision.critical;
        row.v_dir = c >= 0 ? last_.obs.points[static_cast<std::size_t>(c)].v_dir_actual : 0.0;
        row.true_clearance_m = plant_.true_clearance_m();
        row.person = plant_.person().position();
        trace_(row, trace_user_);
    }
}

}  // namespace ms2mm
