// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "rt.hpp"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <time.h>

namespace ms2mm::qnx {

int set_thread_priority(int priority, bool round_robin) {
    struct sched_param param {};
    param.sched_priority = priority;
    return pthread_setschedparam(pthread_self(), round_robin ? SCHED_RR : SCHED_FIFO, &param);
}

bool PulseTimer::start(int chid, int code, int priority, std::int64_t period_ns) {
    stop();
    // A side-channel connection to our own channel (pid 0 = this process).
    coid_ = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid_ == -1) {
        return false;
    }
    code_ = code;
    prio_ = priority;
    period_ns_ = period_ns;
    return arm();
}

bool PulseTimer::arm() {
    struct sigevent ev {};
    SIGEV_PULSE_INIT(&ev, coid_, prio_, _PULSE_CODE_MINAVAIL + code_, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &id_) == -1) {
        return false;
    }
    have_timer_ = true;
    struct itimerspec its {};
    its.it_value.tv_sec = static_cast<time_t>(period_ns_ / 1'000'000'000);
    its.it_value.tv_nsec = static_cast<long>(period_ns_ % 1'000'000'000);
    its.it_interval = its.it_value;
    return timer_settime(id_, 0, &its, nullptr) == 0;
}

bool PulseTimer::set_priority(int priority) {
    if (coid_ == -1) {
        return false;
    }
    if (have_timer_) {
        timer_delete(id_);
        have_timer_ = false;
    }
    prio_ = priority;
    return arm();
}

void PulseTimer::stop() {
    if (have_timer_) {
        timer_delete(id_);
        have_timer_ = false;
    }
    if (coid_ != -1) {
        ConnectDetach(coid_);
        coid_ = -1;
    }
}

double cycles_to_ns(std::uint64_t cycles) {
    const double per_sec = static_cast<double>(SYSPAGE_ENTRY(qtime)->cycles_per_sec);
    return per_sec > 0.0 ? static_cast<double>(cycles) * 1e9 / per_sec : 0.0;
}

}  // namespace ms2mm::qnx
