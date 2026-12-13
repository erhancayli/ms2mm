// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the shared-memory "world" every process maps (POSIX shm_open).
//
//  * SeqLocked<T>: one writer, many readers, no locks. Readers retry while a
//    write is in progress; a writer that died mid-update is repaired by the
//    next write. The payload lives in atomic 64-bit words, so concurrent
//    reads are well defined.
//  * Control: commands from the operator (scenario, person target, mode,
//    load, reset). Single atomic fields, safe for several writers.
//  * RoleHealth: pid, priority and heartbeat of each process.
//  * EventLog: a ring of recent events, safe for several writers.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "protocol.hpp"

namespace ms2mm::app {

static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "need lock-free 64-bit atomics");
static_assert(std::atomic<std::uint32_t>::is_always_lock_free, "need lock-free 32-bit atomics");
static_assert(std::atomic<std::int64_t>::is_always_lock_free, "need lock-free 64-bit atomics");

std::int64_t mono_ns();  // CLOCK_MONOTONIC in nanoseconds

// ---------------------------------------------------------------------------
template <typename T>
class SeqLocked {
    static_assert(std::is_trivially_copyable<T>::value, "payload must be trivially copyable");

public:
    static constexpr std::size_t kWords = (sizeof(T) + 7) / 8;

    void write(const T& value) {
        std::uint64_t buf[kWords] = {};
        std::memcpy(buf, &value, sizeof(T));
        std::uint32_t s = seq_.load(std::memory_order_relaxed);
        if (s & 1u) {
            ++s;  // a previous writer stopped half-way: start from an even value
        }
        seq_.store(s + 1u, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        for (std::size_t i = 0; i < kWords; ++i) {
            words_[i].store(buf[i], std::memory_order_relaxed);
        }
        seq_.store(s + 2u, std::memory_order_release);
    }

    // False if never written or if no consistent copy was obtained.
    bool read(T& out, int max_tries = 64) const {
        std::uint64_t buf[kWords];
        for (int t = 0; t < max_tries; ++t) {
            const std::uint32_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 & 1u) {
                continue;
            }
            for (std::size_t i = 0; i < kWords; ++i) {
                buf[i] = words_[i].load(std::memory_order_relaxed);
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint32_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                if (s1 == 0u) {
                    return false;
                }
                std::memcpy(&out, buf, sizeof(T));
                return true;
            }
        }
        return false;
    }

    std::uint32_t version() const { return seq_.load(std::memory_order_acquire); }

private:
    std::atomic<std::uint32_t> seq_{0};
    std::atomic<std::uint64_t> words_[kWords];
};

// ---------------------------------------------------------------------------
// Published states (plain data).

struct RobotState {
    std::int64_t t_ns;
    double q1, q2;
    double dq1, dq2;    // actual joint velocities
    double ndq1, ndq2;  // joint velocities at 100 % override (where it is heading)
    double s, target;   // actual speed override and target in effect
    double person_x, person_y, person_vx, person_vy, person_r;  // ground truth
    double true_clearance, min_true_clearance;
    std::int32_t placements, place_index;
    std::uint32_t failsafe_latched, failsafe_stops;
    std::uint32_t accepted, stale;
    std::uint32_t contact_ticks, scenario_active;
    std::int32_t scenario_index;
    std::uint32_t loops;
};

struct ScannerState {
    std::int64_t t_ns;
    std::int64_t last_sample_ns;
    double mx, my;  // last measured person position
    std::uint32_t seq, send_errors;
    std::uint32_t connected, mode;
    std::int32_t priority;
    std::uint32_t no_world;  // samples skipped: no fresh ground truth
};

struct GuardianState {
    std::int64_t t_ns, sample_ns;
    std::uint32_t zone, cause, budget_event, budget_ok;
    double speed, allowed, min_clearance;
    std::int32_t critical_link;
    std::uint32_t approach;
    double critical_t, critical_clearance, critical_vdir_actual, critical_vdir_nominal;
    double v_h, v_r, v_max, t_r, t_s, s_h, s_r, s_s, c_z, s_p, mm_per_ms;
    std::uint64_t samples;
    std::uint32_t sample_gaps, late_decisions, silent, robot_missing;
    std::uint32_t protective_stops, failsafe_stops, restarts, send_errors;
    std::uint32_t budget_misses;  // all budget events together (a count, no timing)
    std::uint32_t mode;
    std::int32_t priority;
    std::uint32_t connected;
    // Internal timing of the guardian's own work per sample (ClockCycles),
    // for our own verification only. Never shown in public mode and never
    // published (see README, notice 3).
    double work_ns_last, work_ns_max;
    double age_ns_max;  // oldest sample at decision time (internal only)
};

// ---------------------------------------------------------------------------

struct Control {
    std::atomic<std::uint32_t> mode;         // Mode
    std::atomic<std::uint32_t> load_on;      // 0 / 1
    std::atomic<std::uint32_t> public_mode;  // 1: no measured timing in any output
    std::atomic<std::uint32_t> reset_seq;    // operator reset requests
    std::atomic<std::uint32_t> budget_profile;  // cell::BudgetProfile, read at process start
    std::atomic<std::uint64_t> scenario;     // (request seq << 32) | scenario index
    std::atomic<std::uint64_t> person;       // (request seq << 32) | x mm (16) | y mm (16)
};

// Person requests: walk to (x, y) or stop where you are.
void request_scenario(Control& c, unsigned index);
void request_person_target(Control& c, double x_m, double y_m);
void request_person_stop(Control& c);
void request_reset(Control& c);

struct PersonRequest {
    bool stop = false;
    double x = 0.0;
    double y = 0.0;
};

// Each returns true once per new request (last_seq is the caller's memory).
bool poll_scenario(const Control& c, std::uint32_t& last_seq, unsigned& index);
bool poll_person(const Control& c, std::uint32_t& last_seq, PersonRequest& out);
std::uint32_t scenario_seq(const Control& c);
std::uint32_t person_seq(const Control& c);

struct RoleHealth {
    std::atomic<std::int32_t> pid;
    std::atomic<std::int32_t> priority;
    std::atomic<std::int64_t> beat_ns;  // last heartbeat, CLOCK_MONOTONIC
    std::atomic<std::uint32_t> restarts;
    std::atomic<std::uint32_t> state;   // 0 not running, 1 running
};

// ---------------------------------------------------------------------------

enum class EventCode : std::uint16_t {
    None = 0,
    RoleStarted,        // a = pid, b = priority
    RoleExited,         // a = pid
    RoleRestarted,      // a = new pid
    ZoneChanged,        // a = zone, b = cause
    BudgetMissed,       // a = BudgetEvent
    RobotFailSafe,      // a = fail-safe count
    ModeChanged,        // a = Mode
    LoadChanged,        // a = 0 / 1
    ScenarioStarted,    // a = scenario index
    OperatorReset,
    ContactWhileMoving  // a = count (must never happen)
};

const char* event_name(EventCode c);

struct Event {
    std::int64_t t_ns = 0;
    std::uint16_t role = 0;
    std::uint16_t code = 0;
    std::int32_t a = 0;
    std::int32_t b = 0;
    std::int32_t c = 0;
};
static_assert(sizeof(Event) == 24, "Event must fit three 64-bit words");

class EventLog {
public:
    static constexpr std::uint64_t kSlots = 128;

    void push(const Event& e);
    std::uint64_t head() const { return head_.load(std::memory_order_acquire); }
    // False if the slot was overwritten since, or is still being written.
    bool read(std::uint64_t index, Event& out) const;

private:
    struct Slot {
        std::atomic<std::uint64_t> seq;
        std::atomic<std::uint64_t> w[3];
    };
    std::atomic<std::uint64_t> head_;
    Slot slots_[kSlots];
};

void log_event(EventLog& log, Role role, EventCode code, std::int32_t a = 0, std::int32_t b = 0,
               std::int32_t c = 0);

// ---------------------------------------------------------------------------

inline constexpr std::uint32_t kWorldMagic = 0x4D53324Du;  // "MS2M"
inline constexpr std::uint32_t kWorldVersion = 2;
inline constexpr const char* kWorldShmName = "/ms2mm";

struct World {
    std::atomic<std::uint32_t> magic;
    std::atomic<std::uint32_t> version;
    std::atomic<std::uint32_t> size;
    std::atomic<std::uint32_t> init_state;  // 0 new, 1 initialising, 2 ready
    std::atomic<std::int64_t> created_ns;
    Control control;
    RoleHealth health[kRoleCount];
    SeqLocked<RobotState> robot;
    SeqLocked<ScannerState> scanner;
    SeqLocked<GuardianState> guardian;
    EventLog events;
};

// Maps the shared world, creating and initialising it if needed.
// Returns nullptr and sets *error on failure.
World* open_world(const char** error);
void close_world(World* w);
bool unlink_world();

// Initialises a zero-filled World in ordinary memory (tests).
void init_world_in_place(World* w);

// Heartbeat helpers for a role's own health entry.
void health_started(World& w, Role r, int priority);
void health_beat(World& w, Role r);
void health_priority(World& w, Role r, int priority);

}  // namespace ms2mm::app
