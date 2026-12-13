// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm developer tool (host only): a preview of the web panel without a
// QNX target. One process runs the cell, the scanner and the guardian in a
// single loop (like the reference model) in real time and serves the same
// panel as `ms2mm web`. It is for working on the panel only: there are no
// separate processes, no priorities and no message passing here, so the
// mode and load switches have no effect. The real system runs on QNX OS.
//
//   build/host/panel_preview [port]
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>

#include <unistd.h>

#include "cell_layout.hpp"
#include "guardian_core.hpp"
#include "plant.hpp"
#include "robot_safety.hpp"
#include "ssm.hpp"
#include "web.hpp"
#include "world.hpp"

using namespace ms2mm;

namespace {

std::atomic<bool> g_run{true};

void run_cell(app::World& w) {
    const ReactionBudget b = cell::budget();
    const GuardConfig gc = cell::guard_config(b);
    const PlantConfig pc = default_plant_config();
    CellPlant plant(pc);
    GuardianCore guardian(GuardianConfig{b, gc, pc.arm, pc.person_radius_m});
    RobotSafety safety(RobotSafetyConfig{b, gc.failsafe_dwell_ns, gc.failsafe_auto_reset});
    Rng rng(42);
    constexpr std::int64_t kTick = 2'000'000;
    std::uint32_t scen_seq = app::scenario_seq(w.control);
    std::uint32_t person_seq = app::person_seq(w.control);
    std::uint32_t reset_seq = w.control.reset_seq.load();
    int scenario_index = -1;
    GuardianResult last;
    bool have_zone = false;
    Zone zone = Zone::FailSafe;
    std::uint32_t misses = 0;
    std::uint32_t robot_fs = 0;
    const int pid = static_cast<int>(getpid());
    for (app::Role r : {app::Role::Robot, app::Role::Scanner, app::Role::Guardian}) {
        app::health_started(w, r, app::role_priority(r, app::Mode::Correct));
        w.health[static_cast<unsigned>(r)].pid.store(pid);
    }

    const auto t0 = std::chrono::steady_clock::now();
    std::int64_t now = 0;
    std::int64_t next_sample = 0;
    while (g_run.load()) {
        now += kTick;
        std::this_thread::sleep_until(t0 + std::chrono::nanoseconds(now));
        const double dt = static_cast<double>(kTick) * 1e-9;

        unsigned idx = 0;
        if (app::poll_scenario(w.control, scen_seq, idx)) {
            const cell::Scenario& sc = cell::scenario(static_cast<int>(idx));
            plant.person().play(sc.steps, sc.n_steps);
            scenario_index = static_cast<int>(idx);
            app::log_event(w.events, app::Role::Robot, app::EventCode::ScenarioStarted,
                           static_cast<std::int32_t>(idx));
        }
        app::PersonRequest req;
        if (app::poll_person(w.control, person_seq, req)) {
            if (req.stop) {
                plant.person().stop();
            } else {
                plant.person().walk_to(Vec2{req.x, req.y}, PersonModel::kMaxSpeed);
            }
        }
        if (w.control.reset_seq.load() != reset_seq) {
            reset_seq = w.control.reset_seq.load();
            safety.operator_reset();
            guardian.operator_reset();
        }

        plant.step_person(dt);
        RobotSnapshot snap;
        snap.valid = true;
        snap.q = plant.q();
        snap.dq_nominal = plant.dq_nominal();
        snap.dq_actual = plant.dq_actual();
        if (now >= next_sample) {
            const std::int64_t sample_ns = next_sample;
            next_sample += b.sample_period_ns;
            const Vec2 m = plant.person().position() + random_in_disc(rng, cell::kSensorNoise);
            last = guardian.on_sample(sample_ns, true, m, snap, sample_ns + 1'000'000);
            if (last.budget_event != BudgetEvent::None) {
                ++misses;
            }
            safety.on_command(sample_ns, sample_ns + 1'000'000, last.decision.speed_fraction);
            if (!have_zone || last.decision.zone != zone) {
                have_zone = true;
                zone = last.decision.zone;
                app::log_event(w.events, app::Role::Guardian, app::EventCode::ZoneChanged,
                               static_cast<std::int32_t>(zone),
                               static_cast<std::int32_t>(last.decision.cause));
            }
        }
        plant.step_robot(dt, safety.tick(now));
        if (safety.stats().failsafe_stops != robot_fs) {
            robot_fs = safety.stats().failsafe_stops;
            app::log_event(w.events, app::Role::Robot, app::EventCode::RobotFailSafe,
                           static_cast<std::int32_t>(robot_fs));
        }

        if ((now / kTick) % 5 != 0) {
            continue;  // publish every 10 ms
        }
        app::RobotState s{};
        s.q1 = plant.q().q1;
        s.q2 = plant.q().q2;
        s.s = plant.speed_fraction();
        s.target = safety.target();
        s.person_x = plant.person().position().x;
        s.person_y = plant.person().position().y;
        s.person_vx = plant.person().velocity().x;
        s.person_vy = plant.person().velocity().y;
        s.person_r = plant.person().radius();
        s.true_clearance = plant.true_clearance_m();
        s.placements = plant.placements();
        s.place_index = plant.place_index();
        s.failsafe_latched = safety.failsafe_latched() ? 1u : 0u;
        s.failsafe_stops = safety.stats().failsafe_stops;
        s.contact_ticks = static_cast<std::uint32_t>(plant.contact_ticks_moving());
        s.scenario_active = plant.person().scripted() ? 1u : 0u;
        s.scenario_index = scenario_index;
        w.robot.write(s);

        const GuardDecision& d = last.decision;
        app::GuardianState g{};
        g.zone = static_cast<std::uint32_t>(d.zone);
        g.cause = static_cast<std::uint32_t>(d.cause);
        g.budget_ok = last.budget_event == BudgetEvent::None ? 1u : 0u;
        g.speed = d.speed_fraction;
        g.allowed = d.allowed_fraction;
        g.min_clearance = d.min_clearance_m;
        g.critical_link = -1;
        if (d.critical >= 0 && d.critical < last.obs.n_points) {
            const PointObservation& pt = last.obs.points[static_cast<std::size_t>(d.critical)];
            g.critical_link = pt.link;
            g.critical_t = pt.t;
        }
        g.approach = static_cast<std::uint32_t>(d.required.approach);
        g.v_h = d.required.v_h;
        g.v_r = d.required.v_r;
        g.t_r = d.required.t_r;
        g.t_s = d.required.t_s;
        g.s_h = d.required.s_h;
        g.s_r = d.required.s_r;
        g.s_s = d.required.s_s;
        g.c_z = d.required.c_z;
        g.s_p = d.required.s_p;
        g.mm_per_ms = mm_per_ms(d.required);
        g.protective_stops = guardian.guard_stats().protective_stops;
        g.failsafe_stops = guardian.guard_stats().failsafe_stops;
        g.budget_misses = misses;
        w.guardian.write(g);
        for (app::Role r : {app::Role::Robot, app::Role::Scanner, app::Role::Guardian}) {
            app::health_beat(w, r);
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    const int port = argc > 1 ? std::atoi(argv[1]) : app::kWebDefaultPort;
    auto mem = std::make_unique<app::World>();
    app::init_world_in_place(mem.get());
    app::World& w = *mem;
    app::health_started(w, app::Role::Web, 0);
    std::printf("panel preview (one process, no QNX): http://localhost:%d/\n", port);
    std::thread cell_thread(run_cell, std::ref(w));
    const int rc = app::run_web(w, port);
    g_run.store(false);
    cell_thread.join();
    return rc;
}
