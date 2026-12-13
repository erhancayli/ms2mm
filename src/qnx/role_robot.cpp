// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm robot role: the simulated robot controller and the cell physics.
//
//  * One thread, one channel (name_attach "ms2mm_robot"):
//      - a 2 ms timer pulse drives the physics at the robot's own priority
//      - guardian commands arrive as messages and are handled at the
//        guardian's (inherited) priority
//  * RobotSafety (core) checks command freshness, applies the reaction delay
//    and latches a fail-safe stop when information expires.
//  * The person is simulated here too (ground truth for the scanner).
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>

#include "cell_layout.hpp"
#include "plant.hpp"
#include "protocol.hpp"
#include "robot_safety.hpp"
#include "roles.hpp"
#include "rt.hpp"

namespace ms2mm::qnx {

namespace {

constexpr std::int64_t kTickNs = 2'000'000;       // 500 Hz
constexpr std::int64_t kMaxCatchUpNs = 100'000'000;

// Receive buffer: a pulse, a system message header or our command.
union RobotRx {
    RobotRx() : type(0) {}
    std::uint16_t type;
    struct _pulse pulse;
    app::CommandMsg command;
};

class RobotProcess {
public:
    explicit RobotProcess(app::World& w)
        : w_(w),
          plant_(default_plant_config()),
          safety_(RobotSafetyConfig{cell::budget(), cell::guard_config(cell::budget()).failsafe_dwell_ns,
                                    cell::guard_config(cell::budget()).failsafe_auto_reset}) {}

    int run() {
        const int prio = app::role_priority(app::Role::Robot, app::Mode::Correct);
        if (const int e = set_thread_priority(prio); e != 0) {
            std::fprintf(stderr, "robot: cannot set priority %d (error %d)\n", prio, e);
        }
        if (!plant_.ok()) {
            std::fprintf(stderr, "robot: invalid cell configuration\n");
            return 1;
        }
        att_ = name_attach(nullptr, app::kRobotName, 0);
        if (att_ == nullptr) {
            std::perror("robot: name_attach");
            return 1;
        }
        if (!timer_.start(att_->chid, app::kPulseTick, prio, kTickNs)) {
            std::perror("robot: timer");
            return 1;
        }
        scenario_seq_ = app::scenario_seq(w_.control);
        person_seq_ = app::person_seq(w_.control);
        reset_seq_ = w_.control.reset_seq.load();
        last_tick_ns_ = app::mono_ns();
        app::health_started(w_, app::Role::Robot, prio);
        app::log_event(w_.events, app::Role::Robot, app::EventCode::RoleStarted,
                       static_cast<std::int32_t>(getpid()), prio);
        std::printf("robot: running (pid %d, priority %d)\n", static_cast<int>(getpid()), prio);
        std::fflush(stdout);

        for (;;) {
            RobotRx rx;
            const rcvid_t rcvid = MsgReceive(att_->chid, &rx, sizeof rx, nullptr);
            if (rcvid == -1) {
                if (errno == EINTR) {
                    continue;
                }
                std::perror("robot: MsgReceive");
                return 1;
            }
            if (rcvid == 0) {
                on_pulse(rx.pulse);
                continue;
            }
            on_message(rcvid, rx);
        }
    }

private:
    void on_pulse(const struct _pulse& p) {
        if (p.code == _PULSE_CODE_MINAVAIL + app::kPulseTick) {
            tick();
        } else if (p.code == _PULSE_CODE_DISCONNECT) {
            ConnectDetach(p.scoid);  // a client went away
        }
        // _PULSE_CODE_UNBLOCK: we always reply at once, nothing to do.
    }

    void on_message(rcvid_t rcvid, const RobotRx& rx) {
        if (rx.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, nullptr, 0);
            return;
        }
        if (rx.type <= _IO_MAX || rx.type != app::kMsgCommand ||
            rx.command.version != app::kProtocolVersion) {
            MsgError(rcvid, ENOSYS);
            return;
        }
        // Runs at the guardian's priority (priority inheritance).
        const std::int64_t now = app::mono_ns();
        const BudgetEvent verdict =
            safety_.on_command(rx.command.sample_ns, now, rx.command.speed_fraction);
        app::CommandReply reply;
        reply.accepted_ns = now;
        reply.verdict = static_cast<std::uint32_t>(verdict);
        MsgReply(rcvid, EOK, &reply, sizeof reply);
    }

    void poll_control() {
        unsigned index = 0;
        if (app::poll_scenario(w_.control, scenario_seq_, index)) {
            const cell::Scenario& sc = cell::scenario(static_cast<int>(index));
            plant_.person().play(sc.steps, sc.n_steps);
            scenario_index_ = static_cast<int>(index);
            app::log_event(w_.events, app::Role::Robot, app::EventCode::ScenarioStarted,
                           static_cast<std::int32_t>(index));
        }
        app::PersonRequest req;
        if (app::poll_person(w_.control, person_seq_, req)) {
            if (req.stop) {
                plant_.person().stop();
            } else {
                plant_.person().walk_to(Vec2{req.x, req.y}, PersonModel::kMaxSpeed);
            }
        }
        const std::uint32_t r = w_.control.reset_seq.load(std::memory_order_acquire);
        if (r != reset_seq_) {
            reset_seq_ = r;
            safety_.operator_reset();
            app::log_event(w_.events, app::Role::Robot, app::EventCode::OperatorReset);
        }
    }

    void tick() {
        const std::int64_t now = app::mono_ns();
        poll_control();
        std::int64_t t = std::max(last_tick_ns_, now - kMaxCatchUpNs);
        while (t < now) {
            const std::int64_t step = std::min(kTickNs, now - t);
            t += step;
            const double dt = static_cast<double>(step) * 1e-9;
            plant_.step_person(dt);
            const double target = safety_.tick(t);
            plant_.step_robot(dt, target);
        }
        last_tick_ns_ = now;
        ++loops_;

        const RobotSafetyStats& st = safety_.stats();
        if (st.failsafe_stops != last_failsafe_) {
            last_failsafe_ = st.failsafe_stops;
            app::log_event(w_.events, app::Role::Robot, app::EventCode::RobotFailSafe,
                           static_cast<std::int32_t>(st.failsafe_stops));
        }
        if (plant_.contact_ticks_moving() != last_contacts_) {
            last_contacts_ = plant_.contact_ticks_moving();
            app::log_event(w_.events, app::Role::Robot, app::EventCode::ContactWhileMoving,
                           last_contacts_);
        }
        publish(now);
        app::health_beat(w_, app::Role::Robot);
    }

    void publish(std::int64_t now) {
        app::RobotState s{};
        s.t_ns = now;
        const JointPos q = plant_.q();
        const JointVel dqa = plant_.dq_actual();
        const JointVel dqn = plant_.dq_nominal();
        s.q1 = q.q1;
        s.q2 = q.q2;
        s.dq1 = dqa.dq1;
        s.dq2 = dqa.dq2;
        s.ndq1 = dqn.dq1;
        s.ndq2 = dqn.dq2;
        s.s = plant_.speed_fraction();
        s.target = safety_.target();
        const PersonModel& person = plant_.person();
        s.person_x = person.position().x;
        s.person_y = person.position().y;
        s.person_vx = person.velocity().x;
        s.person_vy = person.velocity().y;
        s.person_r = person.radius();
        s.true_clearance = plant_.true_clearance_m();
        s.min_true_clearance = plant_.min_true_clearance_m();
        s.placements = plant_.placements();
        s.place_index = plant_.place_index();
        s.failsafe_latched = safety_.failsafe_latched() ? 1u : 0u;
        s.failsafe_stops = safety_.stats().failsafe_stops;
        s.accepted = safety_.stats().accepted;
        s.stale = safety_.stats().stale;
        s.contact_ticks = static_cast<std::uint32_t>(plant_.contact_ticks_moving());
        s.scenario_active = person.scripted() ? 1u : 0u;
        s.scenario_index = scenario_index_;
        s.loops = loops_;
        w_.robot.write(s);
    }

    app::World& w_;
    CellPlant plant_;
    RobotSafety safety_;
    PulseTimer timer_;
    name_attach_t* att_ = nullptr;
    std::int64_t last_tick_ns_ = 0;
    std::uint32_t scenario_seq_ = 0;
    std::uint32_t person_seq_ = 0;
    std::uint32_t reset_seq_ = 0;
    int scenario_index_ = -1;
    std::uint32_t loops_ = 0;
    std::uint32_t last_failsafe_ = 0;
    int last_contacts_ = 0;
};

}  // namespace

int run_robot(app::World& w) {
    static RobotProcess robot(w);  // static: large object, lives for the whole process
    return robot.run();
}

}  // namespace ms2mm::qnx
