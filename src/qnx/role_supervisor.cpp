// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm supervisor role.
//
//  * Starts robot, guardian, scanner and load with posix_spawn().
//  * Subscribes to process-death notifications from the process manager
//    (procmgr_event_notify_add with PROCMGR_EVENT_PROCESS_DEATH). The pulse
//    is registered with MsgRegisterEvent(..., SYSMGR_COID) and marked
//    updateable, so it carries the PID of the process that died.
//  * Restarts a dead role after a short delay. While it is gone, the robot's
//    own watchdog has already stopped the robot (fail-safe); the restarted
//    guardian starts in fail-safe and releases only after a healthy dwell.
//  * A 100 ms timer also reaps children with waitpid(), as a fallback.
//  * Ctrl+C / SIGTERM: stops all children and exits.
#include <errno.h>
#include <signal.h>
#include <spawn.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>

#include "protocol.hpp"
#include "roles.hpp"
#include "rt.hpp"

extern char** environ;

namespace ms2mm::qnx {

namespace {

constexpr std::int64_t kTickNs = 100'000'000;
constexpr std::int64_t kRestartDelayNs = 300'000'000;
constexpr int kMaxChildren = 6;

volatile sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

struct Child {
    app::Role role = app::Role::Robot;
    pid_t pid = -1;
    std::int64_t restart_at_ns = -1;  // -1: no restart pending
    bool started_once = false;
};

class SupervisorProcess {
public:
    SupervisorProcess(app::World& w, const char* self_path) : w_(w), self_(self_path) {}

    int run(bool with_load) {
        prio_ = app::role_priority(app::Role::Supervisor, app::Mode::Correct);
        if (const int e = set_thread_priority(prio_); e != 0) {
            std::fprintf(stderr, "supervisor: cannot set priority %d (error %d)\n", prio_, e);
        }
        chid_ = ChannelCreate(_NTO_CHF_PRIVATE);
        if (chid_ == -1) {
            std::perror("supervisor: ChannelCreate");
            return 1;
        }
        subscribe_to_deaths();
        if (!tick_.start(chid_, app::kPulseTick, prio_, kTickNs)) {
            std::perror("supervisor: timer");
            return 1;
        }
        ::signal(SIGINT, on_signal);
        ::signal(SIGTERM, on_signal);

        app::health_started(w_, app::Role::Supervisor, prio_);
        app::log_event(w_.events, app::Role::Supervisor, app::EventCode::RoleStarted,
                       static_cast<std::int32_t>(getpid()), prio_);
        std::printf("supervisor: running (pid %d, priority %d)\n", static_cast<int>(getpid()), prio_);
        std::fflush(stdout);

        // Ground truth first, then the safety chain from the robot side.
        add(app::Role::Robot);
        add(app::Role::Guardian);
        add(app::Role::Scanner);
        if (with_load) {
            add(app::Role::Load);
        }
        add(app::Role::Web);  // the operator panel, lowest priority
        for (int i = 0; i < n_children_; ++i) {
            spawn(children_[i]);
            usleep(100'000);
        }

        while (g_stop == 0) {
            struct _pulse p;
            const rcvid_t rcvid = MsgReceive(chid_, &p, sizeof p, nullptr);
            if (rcvid == -1) {
                if (errno == EINTR) {
                    continue;  // a signal: the loop condition decides
                }
                std::perror("supervisor: MsgReceive");
                break;
            }
            if (rcvid > 0) {
                MsgError(rcvid, ENOSYS);
                continue;
            }
            if (p.code == _PULSE_CODE_MINAVAIL + app::kPulseDeath) {
                on_death(static_cast<pid_t>(p.value.sival_int));
            } else if (p.code == _PULSE_CODE_MINAVAIL + app::kPulseTick) {
                on_tick();
            }
        }
        shutdown();
        return 0;
    }

private:
    void subscribe_to_deaths() {
        const int coid = ConnectAttach(0, 0, chid_, _NTO_SIDE_CHANNEL, 0);
        if (coid == -1) {
            std::perror("supervisor: ConnectAttach");
            return;
        }
        struct sigevent ev {};
        SIGEV_PULSE_INIT(&ev, coid, prio_, _PULSE_CODE_MINAVAIL + app::kPulseDeath, 0);
        SIGEV_MAKE_UPDATEABLE(&ev);  // the process manager puts the PID in the value
        if (MsgRegisterEvent(&ev, SYSMGR_COID) == -1) {
            std::perror("supervisor: MsgRegisterEvent");
        }
        if (procmgr_event_notify_add(PROCMGR_EVENT_PROCESS_DEATH, &ev) == -1) {
            std::perror("supervisor: procmgr_event_notify_add (falling back to waitpid polling)");
        } else {
            death_events_ = true;
        }
    }

    void add(app::Role r) {
        if (n_children_ < kMaxChildren) {
            children_[n_children_++].role = r;
        }
    }

    Child* find(pid_t pid) {
        for (int i = 0; i < n_children_; ++i) {
            if (children_[i].pid == pid && pid > 0) {
                return &children_[i];
            }
        }
        return nullptr;
    }

    void spawn(Child& c) {
        char role[16];
        std::snprintf(role, sizeof role, "%s", app::role_name(c.role));
        char* argv[] = {const_cast<char*>(self_), role, nullptr};
        pid_t pid = -1;
        const bool has_slash = std::strchr(self_, '/') != nullptr;
        const int rc = has_slash ? posix_spawn(&pid, self_, nullptr, nullptr, argv, environ)
                                 : posix_spawnp(&pid, self_, nullptr, nullptr, argv, environ);
        if (rc != 0) {
            std::fprintf(stderr, "supervisor: cannot start %s (error %d)\n", role, rc);
            c.restart_at_ns = app::mono_ns() + kRestartDelayNs;  // try again later
            return;
        }
        c.pid = pid;
        c.restart_at_ns = -1;
        if (c.started_once) {
            w_.health[static_cast<unsigned>(c.role)].restarts.fetch_add(1u);
            app::log_event(w_.events, app::Role::Supervisor, app::EventCode::RoleRestarted,
                           static_cast<std::int32_t>(pid), static_cast<std::int32_t>(c.role));
            std::printf("supervisor: restarted %s (pid %d)\n", role, static_cast<int>(pid));
        } else {
            std::printf("supervisor: started %s (pid %d)\n", role, static_cast<int>(pid));
        }
        c.started_once = true;
        std::fflush(stdout);
    }

    void child_gone(Child& c) {
        int status = 0;
        waitpid(c.pid, &status, WNOHANG);  // reap if it is already a zombie
        app::log_event(w_.events, app::Role::Supervisor, app::EventCode::RoleExited,
                       static_cast<std::int32_t>(c.pid), static_cast<std::int32_t>(c.role));
        w_.health[static_cast<unsigned>(c.role)].state.store(0u);
        std::printf("supervisor: %s (pid %d) is gone, restarting\n", app::role_name(c.role),
                    static_cast<int>(c.pid));
        std::fflush(stdout);
        c.pid = -1;
        c.restart_at_ns = app::mono_ns() + kRestartDelayNs;
    }

    void on_death(pid_t pid) {
        if (Child* c = find(pid)) {
            child_gone(*c);
        }
    }

    void on_tick() {
        // Fallback and zombie collection.
        for (;;) {
            int status = 0;
            const pid_t pid = waitpid(-1, &status, WNOHANG);
            if (pid <= 0) {
                break;
            }
            if (Child* c = find(pid)) {
                child_gone(*c);
            }
        }
        const std::int64_t now = app::mono_ns();
        for (int i = 0; i < n_children_; ++i) {
            Child& c = children_[i];
            if (c.pid == -1 && c.restart_at_ns >= 0 && now >= c.restart_at_ns && g_stop == 0) {
                spawn(c);
            }
        }
        app::health_beat(w_, app::Role::Supervisor);
    }

    void shutdown() {
        std::printf("supervisor: stopping all processes\n");
        for (int i = 0; i < n_children_; ++i) {
            if (children_[i].pid > 0) {
                kill(children_[i].pid, SIGTERM);
            }
        }
        usleep(200'000);
        for (int i = 0; i < n_children_; ++i) {
            if (children_[i].pid > 0) {
                kill(children_[i].pid, SIGKILL);
                int status = 0;
                waitpid(children_[i].pid, &status, 0);
                w_.health[static_cast<unsigned>(children_[i].role)].state.store(0u);
            }
        }
        w_.health[static_cast<unsigned>(app::Role::Supervisor)].state.store(0u);
    }

    app::World& w_;
    const char* self_;
    int prio_ = 10;
    int chid_ = -1;
    bool death_events_ = false;
    PulseTimer tick_;
    Child children_[kMaxChildren];
    int n_children_ = 0;
};

}  // namespace

int run_supervisor(app::World& w, const char* self_path, bool with_load) {
    static SupervisorProcess sup(w, self_path);
    return sup.run(with_load);
}

}  // namespace ms2mm::qnx
