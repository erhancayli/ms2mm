// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: small real-time helpers for QNX OS 8.0.
//
//  * set_thread_priority: POSIX scheduling priority of the calling thread
//  * PulseTimer: a periodic CLOCK_MONOTONIC timer that delivers a pulse to
//    one of our channels; its pulse priority can be changed at runtime
//    (the receiving thread runs at the priority of the pulse)
//  * cycles_to_ns: converts ClockCycles() differences (internal checks only)
#pragma once

#include <cstdint>
#include <ctime>

namespace ms2mm::qnx {

// Sets the calling thread's priority (SCHED_FIFO by default). Returns 0 or
// the error number.
int set_thread_priority(int priority, bool round_robin = false);

class PulseTimer {
public:
    PulseTimer() = default;
    PulseTimer(const PulseTimer&) = delete;
    PulseTimer& operator=(const PulseTimer&) = delete;
    ~PulseTimer() { stop(); }

    // Delivers pulse code (_PULSE_CODE_MINAVAIL + code) to channel chid every
    // period_ns, at the given pulse priority. Returns false on failure.
    bool start(int chid, int code, int priority, std::int64_t period_ns);

    // Re-creates the timer with a new pulse priority.
    bool set_priority(int priority);

    void stop();
    int priority() const { return prio_; }

private:
    bool arm();

    int coid_ = -1;
    int code_ = 0;
    int prio_ = 10;
    std::int64_t period_ns_ = 0;
    timer_t id_{};
    bool have_timer_ = false;
};

double cycles_to_ns(std::uint64_t cycles);

}  // namespace ms2mm::qnx
