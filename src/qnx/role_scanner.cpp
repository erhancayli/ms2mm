// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm scanner role: a simulated safety sensor.
//
//  * A 10 ms timer pulse on a private channel.
//  * Each tick: read the person's true position from the world, add bounded
//    noise (inside the uncertainty Z_d the guardian assumes), timestamp it
//    with the time the position was valid, and MsgSend it to the guardian.
//    The scanner's priority travels with the message (priority inheritance).
//  * Mode changes (correct / naive) re-prioritise the thread and its timer.
//  * If the guardian is gone, the connection is dropped and re-opened later.
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <cstdio>

#include "cell_layout.hpp"
#include "person.hpp"
#include "protocol.hpp"
#include "roles.hpp"
#include "rt.hpp"

namespace ms2mm::qnx {

namespace {

constexpr std::int64_t kPeriodNs = 10'000'000;      // 100 Hz

class ScannerProcess {
public:
    explicit ScannerProcess(app::World& w)
        : w_(w),
          rng_(static_cast<std::uint64_t>(app::mono_ns()) | 1u),
          // Ground truth older than the detect budget is not sent at all; a
          // younger one is sent with the time it was true, so the guardian
          // judges its age against the budget itself.
          world_max_age_ns_(cell::budget().detect_ns) {}

    int run() {
        mode_ = static_cast<app::Mode>(w_.control.mode.load());
        prio_ = app::role_priority(app::Role::Scanner, mode_);
        if (const int e = set_thread_priority(prio_); e != 0) {
            std::fprintf(stderr, "scanner: cannot set priority %d (error %d)\n", prio_, e);
        }
        chid_ = ChannelCreate(_NTO_CHF_PRIVATE);
        if (chid_ == -1) {
            std::perror("scanner: ChannelCreate");
            return 1;
        }
        if (!timer_.start(chid_, app::kPulseTick, prio_, kPeriodNs)) {
            std::perror("scanner: timer");
            return 1;
        }
        app::health_started(w_, app::Role::Scanner, prio_);
        app::log_event(w_.events, app::Role::Scanner, app::EventCode::RoleStarted,
                       static_cast<std::int32_t>(getpid()), prio_);
        std::printf("scanner: running (pid %d, priority %d, %s mode)\n", static_cast<int>(getpid()),
                    prio_, app::mode_name(mode_));
        std::fflush(stdout);

        for (;;) {
            struct _pulse p;
            const rcvid_t rcvid = MsgReceive(chid_, &p, sizeof p, nullptr);
            if (rcvid == -1) {
                if (errno == EINTR) {
                    continue;
                }
                std::perror("scanner: MsgReceive");
                return 1;
            }
            if (rcvid > 0) {
                MsgError(rcvid, ENOSYS);  // private channel: nobody should send
                continue;
            }
            if (p.code == _PULSE_CODE_MINAVAIL + app::kPulseTick) {
                tick();
            }
        }
    }

private:
    void apply_mode() {
        const auto m = static_cast<app::Mode>(w_.control.mode.load(std::memory_order_acquire));
        if (m == mode_) {
            return;
        }
        mode_ = m;
        prio_ = app::role_priority(app::Role::Scanner, mode_);
        set_thread_priority(prio_);
        timer_.set_priority(prio_);
        app::health_priority(w_, app::Role::Scanner, prio_);
        app::log_event(w_.events, app::Role::Scanner, app::EventCode::ModeChanged,
                       static_cast<std::int32_t>(mode_), prio_);
    }

    void tick() {
        apply_mode();
        const std::int64_t now = app::mono_ns();
        app::RobotState truth{};
        const bool have = w_.robot.read(truth) && now - truth.t_ns <= world_max_age_ns_;
        if (!have) {
            ++no_world_;  // no ground truth: no sample (the guardian will notice)
        } else {
            const Vec2 noise = random_in_disc(rng_, cell::kSensorNoise);
            app::SampleMsg m;
            m.seq = ++seq_;
            m.sample_ns = truth.t_ns;  // the time this position was true
            m.x = truth.person_x + noise.x;
            m.y = truth.person_y + noise.y;
            m.present = 1u;
            last_x_ = m.x;
            last_y_ = m.y;
            last_sample_ns_ = m.sample_ns;
            send(m);
        }
        publish(now);
        app::health_beat(w_, app::Role::Scanner);
    }

    void send(const app::SampleMsg& m) {
        if (coid_ == -1) {
            coid_ = name_open(app::kGuardianName, 0);
            if (coid_ == -1) {
                return;  // guardian not running (yet)
            }
        }
        app::SampleReply reply;
        if (MsgSend(coid_, &m, sizeof m, &reply, sizeof reply) == -1) {
            ++send_errors_;
            name_close(coid_);  // guardian died (ESRCH) or connection gone (EBADF)
            coid_ = -1;
        }
    }

    void publish(std::int64_t now) {
        app::ScannerState s{};
        s.t_ns = now;
        s.last_sample_ns = last_sample_ns_;
        s.mx = last_x_;
        s.my = last_y_;
        s.seq = seq_;
        s.send_errors = send_errors_;
        s.connected = coid_ != -1 ? 1u : 0u;
        s.mode = static_cast<std::uint32_t>(mode_);
        s.priority = prio_;
        s.no_world = no_world_;
        w_.scanner.write(s);
    }

    app::World& w_;
    Rng rng_;
    std::int64_t world_max_age_ns_;
    PulseTimer timer_;
    int chid_ = -1;
    int coid_ = -1;
    app::Mode mode_ = app::Mode::Correct;
    int prio_ = 10;
    std::uint32_t seq_ = 0;
    std::uint32_t send_errors_ = 0;
    std::uint32_t no_world_ = 0;
    std::int64_t last_sample_ns_ = 0;
    double last_x_ = 0.0;
    double last_y_ = 0.0;
};

}  // namespace

int run_scanner(app::World& w) {
    static ScannerProcess scanner(w);
    return scanner.run();
}

}  // namespace ms2mm::qnx
