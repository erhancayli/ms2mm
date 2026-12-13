// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: one binary, one role per process.
//
//   ms2mm supervisor [--no-load]         start and supervise all roles (QNX only)
//   ms2mm robot | scanner | guardian | load   run one process role (QNX only)
//   ms2mm selftest                       run the built-in checks
//   ms2mm status [-w]                    print the shared state (-w: every second)
//   ms2mm events                         print the recent events
//   ms2mm ctl <command> ...              operator commands (see help)
//   ms2mm clean                          remove the shared memory object
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cell_layout.hpp"
#include "control_api.hpp"
#include "protocol.hpp"
#include "selftest.hpp"
#include "status.hpp"
#include "web.hpp"
#include "world.hpp"

#if defined(__QNX__) || defined(MS2MM_QNX_SYNTAX_CHECK)
#include "roles.hpp"
#include "rt.hpp"
#define MS2MM_HAVE_QNX_ROLES 1
#endif

using namespace ms2mm;

namespace {

void usage() {
    std::printf(
        "ms2mm: every millisecond is a millimeter (research prototype, simulation only)\n"
        "\n"
        "usage:\n"
        "  ms2mm supervisor [--vm] [--no-load] start and supervise all roles (QNX);\n"
        "                                     --vm: budget profile for a desktop VM\n"
        "  ms2mm robot|scanner|guardian|load  run one process role (QNX)\n"
        "  ms2mm selftest                     run the built-in checks\n"
        "  ms2mm status [-w]                  shared state once (or every second)\n"
        "  ms2mm events                       recent events\n"
        "  ms2mm pid <role>                   print the pid of a running role\n"
        "  ms2mm ctl scenario <id>            start a person scenario\n"
        "  ms2mm ctl scenarios                list scenarios\n"
        "  ms2mm ctl person <x> <y>           send the person to (x, y) metres\n"
        "  ms2mm ctl home | stop              person: walk out / stand still\n"
        "  ms2mm ctl mode correct|naive       priority configuration\n"
        "  ms2mm ctl load on|off              AI-like CPU load (when the load role runs)\n"
        "  ms2mm ctl reset                    operator reset\n"
        "  ms2mm ctl public on|off            hide / show internal timing in outputs\n"
        "  ms2mm clean                        remove the shared memory object\n"
        "  ms2mm web [port]                   operator panel over HTTP (default port 8080)\n"
        "  ms2mm probe [seconds]              internal machine check (QNX, never publish)\n"
        "\n"
        "Not a safety product. Do not use to protect people.\n");
}

app::World* open_or_die() {
    const char* err = nullptr;
    app::World* w = app::open_world(&err);
    if (w == nullptr) {
        std::fprintf(stderr, "ms2mm: cannot open shared memory: %s\n", err ? err : "?");
        std::exit(1);
    }
    cell::set_budget_profile(static_cast<cell::BudgetProfile>(w->control.budget_profile.load()));
    return w;
}

int cmd_status(bool repeat) {
    app::World* w = open_or_die();
    static char buf[8192];
    do {
        app::format_status(*w, buf, sizeof buf);
        if (repeat) {
            std::printf("\033[H\033[2J");  // clear the terminal
        }
        std::fputs(buf, stdout);
        std::fflush(stdout);
        if (repeat) {
            sleep(1);
        }
    } while (repeat);
    app::close_world(w);
    return 0;
}

int cmd_events() {
    app::World* w = open_or_die();
    static char buf[16384];
    app::format_events(*w, buf, sizeof buf, 40);
    std::fputs(buf, stdout);
    app::close_world(w);
    return 0;
}

int cmd_ctl(int argc, char** argv) {
    if (argc < 3) {
        usage();
        return 2;
    }
    const char* what = argv[2];
    if (std::strcmp(what, "scenarios") == 0) {
        for (int i = 0; i < cell::scenario_count(); ++i) {
            std::printf("%-14s %s\n", cell::scenario(i).id, cell::scenario(i).title);
        }
        return 0;
    }
    app::World* w = open_or_die();
    const app::CtlResult r =
        app::apply_ctl(*w, what, argc > 3 ? argv[3] : nullptr, argc > 4 ? argv[4] : nullptr);
    app::close_world(w);
    switch (r) {
        case app::CtlResult::Ok:
            return 0;
        case app::CtlResult::UnknownScenario:
            std::fprintf(stderr, "unknown scenario (try: ms2mm ctl scenarios)\n");
            return 2;
        case app::CtlResult::OutOfRange:
            std::fprintf(stderr, "person: x and y in metres, within 10 m of the robot base\n");
            return 2;
        case app::CtlResult::BadCommand:
            break;
    }
    usage();
    return 2;
}

int cmd_pid(const char* name) {
    app::Role r = app::Role::Count;
    if (!app::role_from_name(name, r)) {
        std::fprintf(stderr, "unknown role '%s'\n", name ? name : "");
        return 2;
    }
    app::World* w = open_or_die();
    const app::RoleHealth& h = w->health[static_cast<unsigned>(r)];
    const int pid = h.state.load() != 0u ? h.pid.load() : -1;
    app::close_world(w);
    if (pid <= 0) {
        std::fprintf(stderr, "%s is not running\n", name);
        return 1;
    }
    std::printf("%d\n", pid);
    return 0;
}

int cmd_web(int argc, char** argv) {
    app::World* w = open_or_die();
    const int port = argc > 2 ? std::atoi(argv[2]) : app::kWebDefaultPort;
    if (port <= 0 || port > 65535) {
        std::fprintf(stderr, "web: bad port\n");
        return 2;
    }
    int prio = 0;
#ifdef MS2MM_HAVE_QNX_ROLES
    // The panel is the least important work on the target.
    prio = app::role_priority(app::Role::Web, app::Mode::Correct);
    if (const int e = qnx::set_thread_priority(prio); e != 0) {
        std::fprintf(stderr, "web: cannot set priority %d (error %d)\n", prio, e);
    }
#endif
    app::health_started(*w, app::Role::Web, prio);
    app::log_event(w->events, app::Role::Web, app::EventCode::RoleStarted,
                   static_cast<std::int32_t>(getpid()), prio);
    const int rc = app::run_web(*w, port);
    w->health[static_cast<unsigned>(app::Role::Web)].state.store(0u);
    app::close_world(w);
    return rc;
}

#ifdef MS2MM_HAVE_QNX_ROLES
int cmd_role(const char* name, int argc, char** argv) {
    app::World* w = open_or_die();
    if (std::strcmp(name, "supervisor") == 0) {
        bool no_load = false;
        bool vm = false;
        for (int i = 2; i < argc; ++i) {
            no_load = no_load || std::strcmp(argv[i], "--no-load") == 0;
            vm = vm || std::strcmp(argv[i], "--vm") == 0;
        }
        const auto profile = vm ? cell::BudgetProfile::DesktopVm : cell::BudgetProfile::RealTime;
        w->control.budget_profile.store(static_cast<std::uint32_t>(profile));
        cell::set_budget_profile(profile);
        std::printf("supervisor: budget profile %s\n", cell::profile_name(profile));
        return qnx::run_supervisor(*w, argv[0], !no_load);
    }
    if (std::strcmp(name, "robot") == 0) {
        return qnx::run_robot(*w);
    }
    if (std::strcmp(name, "scanner") == 0) {
        return qnx::run_scanner(*w);
    }
    if (std::strcmp(name, "load") == 0) {
        return qnx::run_load(*w);
    }
    return qnx::run_guardian(*w);
}
#endif

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || std::strcmp(argv[1], "help") == 0 || std::strcmp(argv[1], "-h") == 0 ||
        std::strcmp(argv[1], "--help") == 0) {
        usage();
        return argc < 2 ? 2 : 0;
    }
    const char* cmd = argv[1];
    if (std::strcmp(cmd, "selftest") == 0) {
        return app::run_selftest(true);
    }
    if (std::strcmp(cmd, "status") == 0) {
        return cmd_status(argc > 2 && std::strcmp(argv[2], "-w") == 0);
    }
    if (std::strcmp(cmd, "events") == 0) {
        return cmd_events();
    }
    if (std::strcmp(cmd, "ctl") == 0) {
        return cmd_ctl(argc, argv);
    }
    if (std::strcmp(cmd, "clean") == 0) {
        const bool ok = app::unlink_world();
        std::printf("%s\n", ok ? "shared memory removed" : "nothing to remove");
        return 0;
    }
    if (std::strcmp(cmd, "pid") == 0) {
        return cmd_pid(argc > 2 ? argv[2] : nullptr);
    }
    if (std::strcmp(cmd, "probe") == 0) {
#ifdef MS2MM_HAVE_QNX_ROLES
        return qnx::run_probe(argc > 2 ? std::atoi(argv[2]) : 30, 62);
#else
        std::fprintf(stderr, "ms2mm: probe runs on QNX OS only\n");
        return 2;
#endif
    }
    if (std::strcmp(cmd, "web") == 0) {
        return cmd_web(argc, argv);
    }
    if (std::strcmp(cmd, "robot") == 0 || std::strcmp(cmd, "scanner") == 0 ||
        std::strcmp(cmd, "guardian") == 0 || std::strcmp(cmd, "load") == 0 ||
        std::strcmp(cmd, "supervisor") == 0) {
#ifdef MS2MM_HAVE_QNX_ROLES
        return cmd_role(cmd, argc, argv);
#else
        std::fprintf(stderr, "ms2mm: the '%s' role runs on QNX OS only\n", cmd);
        return 2;
#endif
    }
    usage();
    return 2;
}
