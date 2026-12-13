// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm load role: an AI-like CPU load, honestly labelled.
//
// It is NOT an AI model. It stands in for a periodic on-robot inference job:
// one thread per CPU, and every kLoadPeriodNs all threads compute together for
// kLoadBurstNs (small dense matrix products), at priority 15. Enabled with
// "ms2mm ctl load on".
//
// Correct mode: the safety chain (priority 60) preempts the load at once.
// Naive mode: the safety chain (priority 12) waits behind the load, the
// reaction budget is missed and the robot's fail-safe stop takes over.
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <thread>
#include <vector>

#include "protocol.hpp"
#include "roles.hpp"
#include "rt.hpp"

namespace ms2mm::qnx {

namespace {

constexpr int kN = 48;  // matrix size: a few microseconds per product

void sleep_until(std::int64_t t_ns) {
    struct timespec ts {};
    ts.tv_sec = static_cast<time_t>(t_ns / 1'000'000'000);
    ts.tv_nsec = static_cast<long>(t_ns % 1'000'000'000);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) != 0) {
    }
}

void worker(app::World* w, int priority, volatile float* sink) {
    set_thread_priority(priority, true);  // round robin among the load threads
    std::vector<float> a(kN * kN, 0.5f), b(kN * kN, 0.25f), c(kN * kN, 0.0f);
    for (;;) {
        const std::int64_t now = app::mono_ns();
        const std::int64_t next = (now / app::kLoadPeriodNs + 1) * app::kLoadPeriodNs;
        sleep_until(next);  // all threads wake together, aligned to the period
        if (w->control.load_on.load(std::memory_order_acquire) == 0u) {
            continue;
        }
        const std::int64_t end = next + app::kLoadBurstNs;
        while (app::mono_ns() < end) {
            for (int i = 0; i < kN; ++i) {
                for (int k = 0; k < kN; ++k) {
                    const float aik = a[static_cast<std::size_t>(i * kN + k)];
                    for (int j = 0; j < kN; ++j) {
                        c[static_cast<std::size_t>(i * kN + j)] +=
                            aik * b[static_cast<std::size_t>(k * kN + j)];
                    }
                }
            }
            *sink = c[0];
        }
    }
}

}  // namespace

int run_load(app::World& w) {
    const int prio = app::role_priority(app::Role::Load, app::Mode::Correct);
    set_thread_priority(prio, true);
    long cpus = sysconf(_SC_NPROCESSORS_ONLN);
    if (cpus < 1) {
        cpus = 1;
    }
    static volatile float sink = 0.0f;
    std::vector<std::thread> threads;
    for (long i = 0; i < cpus; ++i) {
        threads.emplace_back(worker, &w, prio, &sink);
    }
    app::health_started(w, app::Role::Load, prio);
    app::log_event(w.events, app::Role::Load, app::EventCode::RoleStarted,
                   static_cast<std::int32_t>(getpid()), prio);
    std::printf("load: ready (pid %d, %ld threads, priority %d, off until 'ms2mm ctl load on')\n",
                static_cast<int>(getpid()), cpus, prio);
    std::fflush(stdout);
    for (;;) {
        usleep(200'000);
        app::health_beat(w, app::Role::Load);
    }
}

}  // namespace ms2mm::qnx
