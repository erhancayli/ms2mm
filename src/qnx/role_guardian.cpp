// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm guardian role.
//
//  * name_attach("ms2mm_guardian"): samples arrive from the scanner by
//    MsgSend. The guardian computes the decision (GuardianCore, the same code
//    the tests run), MsgSends the command to the robot and then replies to
//    the scanner. With default channel inheritance this whole path runs at
//    the scanner's priority.
//  * A 10 ms timer pulse checks for a silent sensor and handles mode
//    changes. If the sensor is silent longer than the detect budget, a
//    fail-safe command is sent.
//  * ClockCycles() measures the guardian's own work per sample. It is kept
//    for internal verification only and never shown in public mode.
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>

#include "cell_layout.hpp"
#include "guardian_core.hpp"
#include "protocol.hpp"
#include "roles.hpp"
#include "rt.hpp"

namespace ms2mm::qnx {

namespace {

constexpr std::int64_t kWatchPeriodNs = 10'000'000;
constexpr std::int64_t kRobotMaxAgeNs = 20'000'000;  // robot state must be this fresh

// Receive buffer: a pulse, a system message header or a sample.
union GuardRx {
    GuardRx() : type(0) {}
    std::uint16_t type;
    struct _pulse pulse;
    app::SampleMsg sample;
};

GuardianConfig make_config() {
    GuardianConfig c;
    c.budget = cell::budget();
    c.guard = cell::guard_config(c.budget);
    c.arm = cell::arm();
    c.person_radius_m = cell::kPersonRadius;
    return c;
}

class GuardianProcess {
public:
    explicit GuardianProcess(app::World& w) : w_(w), core_(make_config()) {}

    int run() {
        mode_ = static_cast<app::Mode>(w_.control.mode.load());
        prio_ = app::role_priority(app::Role::Guardian, mode_);
        if (const int e = set_thread_priority(prio_); e != 0) {
            std::fprintf(stderr, "guardian: cannot set priority %d (error %d)\n", prio_, e);
        }
        att_ = name_attach(nullptr, app::kGuardianName, 0);
        if (att_ == nullptr) {
            std::perror("guardian: name_attach");
            return 1;
        }
        if (!watch_.start(att_->chid, app::kPulseWatch, prio_, kWatchPeriodNs)) {
            std::perror("guardian: timer");
            return 1;
        }
        reset_seq_ = w_.control.reset_seq.load();
        app::health_started(w_, app::Role::Guardian, prio_);
        app::log_event(w_.events, app::Role::Guardian, app::EventCode::RoleStarted,
                       static_cast<std::int32_t>(getpid()), prio_);
        std::printf("guardian: running (pid %d, priority %d, %s mode)\n",
                    static_cast<int>(getpid()), prio_, app::mode_name(mode_));
        std::fflush(stdout);

        for (;;) {
            GuardRx rx;
            const rcvid_t rcvid = MsgReceive(att_->chid, &rx, sizeof rx, nullptr);
            if (rcvid == -1) {
                if (errno == EINTR) {
                    continue;
                }
                std::perror("guardian: MsgReceive");
                return 1;
            }
            if (rcvid == 0) {
                on_pulse(rx.pulse);
                continue;
            }
            if (rx.type == _IO_CONNECT) {
                MsgReply(rcvid, EOK, nullptr, 0);
                continue;
            }
            if (rx.type <= _IO_MAX || rx.type != app::kMsgSample ||
                rx.sample.version != app::kProtocolVersion) {
                MsgError(rcvid, ENOSYS);
                continue;
            }
            on_sample(rcvid, rx.sample);
        }
    }

private:
    RobotSnapshot snapshot(std::int64_t now) const {
        RobotSnapshot snap;
        app::RobotState rs{};
        if (!w_.robot.read(rs) || now - rs.t_ns > kRobotMaxAgeNs) {
            return snap;  // valid = false
        }
        snap.valid = true;
        snap.q = JointPos{rs.q1, rs.q2};
        snap.dq_actual = JointVel{rs.dq1, rs.dq2};
        snap.dq_nominal = JointVel{rs.ndq1, rs.ndq2};
        return snap;
    }

    void on_pulse(const struct _pulse& p) {
        if (p.code == _PULSE_CODE_MINAVAIL + app::kPulseWatch) {
            apply_mode();
            poll_reset();
            const std::int64_t now = app::mono_ns();
            GuardianResult r;
            const std::uint32_t silences = core_.stats().silent_sensor;
            if (core_.on_tick(now, snapshot(now), r)) {
                if (core_.stats().silent_sensor != silences) {  // a new silence
                    ++budget_misses_;
                    app::log_event(w_.events, app::Role::Guardian, app::EventCode::BudgetMissed,
                                   static_cast<std::int32_t>(BudgetEvent::SampleGap), 1);
                }
                send_command(r);  // sensor silent: tell the robot to stop
                publish(r, now);
                note_zone(r);
            }
            app::health_beat(w_, app::Role::Guardian);
        } else if (p.code == _PULSE_CODE_DISCONNECT) {
            ConnectDetach(p.scoid);  // the scanner went away
        } else if (p.code == _PULSE_CODE_COIDDEATH) {
            // A server we were connected to (the robot) has gone.
            if (robot_coid_ != -1 && p.value.sival_int == robot_coid_) {
                name_close(robot_coid_);
                robot_coid_ = -1;
            }
        }
    }

    void on_sample(rcvid_t rcvid, const app::SampleMsg& m) {
        const std::uint64_t c0 = ClockCycles();
        const std::int64_t now = app::mono_ns();
        age_max_ = std::max(age_max_, now - m.sample_ns);
        const GuardianResult r =
            core_.on_sample(m.sample_ns, m.present != 0u, Vec2{m.x, m.y}, snapshot(now), now);
        send_command(r);

        app::SampleReply reply;
        reply.zone = static_cast<std::uint32_t>(r.decision.zone);
        reply.cause = static_cast<std::uint32_t>(r.decision.cause);
        reply.speed_fraction = r.decision.speed_fraction;
        MsgReply(rcvid, EOK, &reply, sizeof reply);

        cycles_last_ = ClockCycles() - c0;
        cycles_max_ = std::max(cycles_max_, cycles_last_);
        if (r.budget_event != BudgetEvent::None) {
            ++budget_misses_;
            app::log_event(w_.events, app::Role::Guardian, app::EventCode::BudgetMissed,
                           static_cast<std::int32_t>(r.budget_event));
        }
        publish(r, now);
        note_zone(r);
    }

    void send_command(const GuardianResult& r) {
        if (robot_coid_ == -1) {
            robot_coid_ = name_open(app::kRobotName, 0);
            if (robot_coid_ == -1) {
                return;  // robot not running: it is not moving either
            }
        }
        app::CommandMsg c;
        c.seq = ++cmd_seq_;
        c.sample_ns = r.sample_ns;
        c.speed_fraction = r.decision.speed_fraction;
        c.zone = static_cast<std::uint32_t>(r.decision.zone);
        app::CommandReply reply;
        if (MsgSend(robot_coid_, &c, sizeof c, &reply, sizeof reply) == -1) {
            ++send_errors_;
            name_close(robot_coid_);
            robot_coid_ = -1;
        }
    }

    void apply_mode() {
        const auto m = static_cast<app::Mode>(w_.control.mode.load(std::memory_order_acquire));
        if (m == mode_) {
            return;
        }
        mode_ = m;
        prio_ = app::role_priority(app::Role::Guardian, mode_);
        set_thread_priority(prio_);
        watch_.set_priority(prio_);
        app::health_priority(w_, app::Role::Guardian, prio_);
    }

    void poll_reset() {
        const std::uint32_t r = w_.control.reset_seq.load(std::memory_order_acquire);
        if (r != reset_seq_) {
            reset_seq_ = r;
            core_.operator_reset();
        }
    }

    void note_zone(const GuardianResult& r) {
        if (!have_zone_ || r.decision.zone != last_zone_) {
            have_zone_ = true;
            last_zone_ = r.decision.zone;
            app::log_event(w_.events, app::Role::Guardian, app::EventCode::ZoneChanged,
                           static_cast<std::int32_t>(r.decision.zone),
                           static_cast<std::int32_t>(r.decision.cause));
        }
    }

    void publish(const GuardianResult& r, std::int64_t now) {
        const GuardDecision& d = r.decision;
        app::GuardianState s{};
        s.t_ns = now;
        s.sample_ns = r.sample_ns;
        s.zone = static_cast<std::uint32_t>(d.zone);
        s.cause = static_cast<std::uint32_t>(d.cause);
        s.budget_event = static_cast<std::uint32_t>(r.budget_event);
        s.budget_ok = r.budget_event == BudgetEvent::None ? 1u : 0u;
        s.speed = d.speed_fraction;
        s.allowed = d.allowed_fraction;
        s.min_clearance = d.min_clearance_m;
        s.critical_link = -1;
        if (d.critical >= 0 && d.critical < r.obs.n_points) {
            const PointObservation& pt = r.obs.points[static_cast<std::size_t>(d.critical)];
            s.critical_link = pt.link;
            s.critical_t = pt.t;
            s.critical_clearance = pt.clearance_m;
            s.critical_vdir_actual = pt.v_dir_actual;
            s.critical_vdir_nominal = pt.v_dir_nominal;
        }
        s.approach = static_cast<std::uint32_t>(d.required.approach);
        s.v_h = d.required.v_h;
        s.v_r = d.required.v_r;
        s.v_max = d.required.v_max;
        s.t_r = d.required.t_r;
        s.t_s = d.required.t_s;
        s.s_h = d.required.s_h;
        s.s_r = d.required.s_r;
        s.s_s = d.required.s_s;
        s.c_z = d.required.c_z;
        s.s_p = d.required.s_p;
        s.mm_per_ms = mm_per_ms(d.required);
        const GuardianStats& gs = core_.stats();
        const GuardStats& ls = core_.guard_stats();
        s.samples = gs.samples;
        s.sample_gaps = gs.sample_gaps;
        s.late_decisions = gs.late_decisions;
        s.silent = gs.silent_sensor;
        s.robot_missing = gs.robot_state_missing;
        s.protective_stops = ls.protective_stops;
        s.failsafe_stops = ls.failsafe_stops;
        s.restarts = ls.restarts;
        s.send_errors = send_errors_;
        s.budget_misses = budget_misses_;
        s.mode = static_cast<std::uint32_t>(mode_);
        s.priority = prio_;
        s.connected = robot_coid_ != -1 ? 1u : 0u;
        s.work_ns_last = cycles_to_ns(cycles_last_);
        s.work_ns_max = cycles_to_ns(cycles_max_);
        s.age_ns_max = static_cast<double>(age_max_);
        w_.guardian.write(s);
    }

    app::World& w_;
    GuardianCore core_;
    PulseTimer watch_;
    name_attach_t* att_ = nullptr;
    int robot_coid_ = -1;
    std::uint32_t cmd_seq_ = 0;
    std::uint32_t send_errors_ = 0;
    std::uint32_t budget_misses_ = 0;
    std::uint32_t reset_seq_ = 0;
    app::Mode mode_ = app::Mode::Correct;
    int prio_ = 10;
    bool have_zone_ = false;
    Zone last_zone_ = Zone::FailSafe;
    std::uint64_t cycles_last_ = 0;
    std::uint64_t cycles_max_ = 0;
    std::int64_t age_max_ = 0;
};

}  // namespace

int run_guardian(app::World& w) {
    static GuardianProcess guardian(w);
    return guardian.run();
}

}  // namespace ms2mm::qnx
