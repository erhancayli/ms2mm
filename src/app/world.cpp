// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "world.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>

namespace ms2mm::app {

std::int64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

// ------------------------------------------------------------ control ----

namespace {

constexpr std::int16_t kStopMarker = std::numeric_limits<std::int16_t>::min();

std::uint16_t pack_mm(double m) {
    const double mm = std::clamp(std::round(m * 1000.0), -32000.0, 32000.0);
    return static_cast<std::uint16_t>(static_cast<std::int16_t>(mm));
}

void bump(std::atomic<std::uint64_t>& field, std::uint32_t low) {
    std::uint64_t old = field.load(std::memory_order_relaxed);
    for (;;) {
        const std::uint64_t seq = (old >> 32) + 1u;
        const std::uint64_t next = (seq << 32) | low;
        if (field.compare_exchange_weak(old, next, std::memory_order_acq_rel,
                                        std::memory_order_relaxed)) {
            return;
        }
    }
}

}  // namespace

void request_scenario(Control& c, unsigned index) { bump(c.scenario, index); }

void request_person_target(Control& c, double x_m, double y_m) {
    const std::uint32_t low = (static_cast<std::uint32_t>(pack_mm(x_m)) << 16) | pack_mm(y_m);
    bump(c.person, low);
}

void request_person_stop(Control& c) {
    const std::uint32_t low = static_cast<std::uint32_t>(static_cast<std::uint16_t>(kStopMarker))
                              << 16;
    bump(c.person, low);
}

void request_reset(Control& c) { c.reset_seq.fetch_add(1u, std::memory_order_acq_rel); }

std::uint32_t scenario_seq(const Control& c) {
    return static_cast<std::uint32_t>(c.scenario.load(std::memory_order_acquire) >> 32);
}

std::uint32_t person_seq(const Control& c) {
    return static_cast<std::uint32_t>(c.person.load(std::memory_order_acquire) >> 32);
}

bool poll_scenario(const Control& c, std::uint32_t& last_seq, unsigned& index) {
    const std::uint64_t v = c.scenario.load(std::memory_order_acquire);
    const auto seq = static_cast<std::uint32_t>(v >> 32);
    if (seq == last_seq) {
        return false;
    }
    last_seq = seq;
    index = static_cast<unsigned>(v & 0xFFFFFFFFu);
    return true;
}

bool poll_person(const Control& c, std::uint32_t& last_seq, PersonRequest& out) {
    const std::uint64_t v = c.person.load(std::memory_order_acquire);
    const auto seq = static_cast<std::uint32_t>(v >> 32);
    if (seq == last_seq) {
        return false;
    }
    last_seq = seq;
    const auto xr = static_cast<std::int16_t>(static_cast<std::uint16_t>((v >> 16) & 0xFFFFu));
    const auto yr = static_cast<std::int16_t>(static_cast<std::uint16_t>(v & 0xFFFFu));
    out.stop = xr == kStopMarker;
    out.x = static_cast<double>(xr) / 1000.0;
    out.y = static_cast<double>(yr) / 1000.0;
    return true;
}

// --------------------------------------------------------------- events ----

const char* event_name(EventCode c) {
    switch (c) {
        case EventCode::None: return "none";
        case EventCode::RoleStarted: return "started";
        case EventCode::RoleExited: return "detected exit of";
        case EventCode::RoleRestarted: return "restarted";
        case EventCode::ZoneChanged: return "zone";
        case EventCode::BudgetMissed: return "budget missed";
        case EventCode::RobotFailSafe: return "robot fail-safe stop";
        case EventCode::ModeChanged: return "mode";
        case EventCode::LoadChanged: return "load";
        case EventCode::ScenarioStarted: return "scenario";
        case EventCode::OperatorReset: return "operator reset";
        case EventCode::ContactWhileMoving: return "CONTACT WHILE MOVING";
    }
    return "?";
}

void EventLog::push(const Event& e) {
    const std::uint64_t idx = head_.fetch_add(1u, std::memory_order_acq_rel);
    Slot& s = slots_[idx % kSlots];
    std::uint64_t w[3];
    std::memcpy(w, &e, sizeof(Event));
    s.seq.store(2u * idx + 1u, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    for (int i = 0; i < 3; ++i) {
        s.w[i].store(w[i], std::memory_order_relaxed);
    }
    s.seq.store(2u * idx + 2u, std::memory_order_release);
}

bool EventLog::read(std::uint64_t index, Event& out) const {
    if (index >= head()) {
        return false;
    }
    const Slot& s = slots_[index % kSlots];
    const std::uint64_t want = 2u * index + 2u;
    if (s.seq.load(std::memory_order_acquire) != want) {
        return false;
    }
    std::uint64_t w[3];
    for (int i = 0; i < 3; ++i) {
        w[i] = s.w[i].load(std::memory_order_relaxed);
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    if (s.seq.load(std::memory_order_relaxed) != want) {
        return false;
    }
    std::memcpy(&out, w, sizeof(Event));
    return true;
}

void log_event(EventLog& log, Role role, EventCode code, std::int32_t a, std::int32_t b,
               std::int32_t c) {
    Event e;
    e.t_ns = mono_ns();
    e.role = static_cast<std::uint16_t>(role);
    e.code = static_cast<std::uint16_t>(code);
    e.a = a;
    e.b = b;
    e.c = c;
    log.push(e);
}

// ---------------------------------------------------------------- world ----

namespace {

void initialise(World* w) {
    w->magic.store(kWorldMagic, std::memory_order_relaxed);
    w->version.store(kWorldVersion, std::memory_order_relaxed);
    w->size.store(static_cast<std::uint32_t>(sizeof(World)), std::memory_order_relaxed);
    w->created_ns.store(mono_ns(), std::memory_order_relaxed);
    w->control.mode.store(static_cast<std::uint32_t>(Mode::Correct), std::memory_order_relaxed);
    w->control.load_on.store(0u, std::memory_order_relaxed);
    w->control.public_mode.store(1u, std::memory_order_relaxed);  // safe default
    w->init_state.store(2u, std::memory_order_release);
}

}  // namespace

void init_world_in_place(World* w) {
    std::memset(static_cast<void*>(w), 0, sizeof(World));
    new (w) World;
    initialise(w);
}

World* open_world(const char** error) {
    const char* dummy = nullptr;
    const char** err = error != nullptr ? error : &dummy;
    const int fd = shm_open(kWorldShmName, O_RDWR | O_CREAT, 0660);
    if (fd < 0) {
        *err = "shm_open failed";
        return nullptr;
    }
    struct stat st {};
    if (fstat(fd, &st) != 0) {
        close(fd);
        *err = "fstat failed";
        return nullptr;
    }
    if (st.st_size == 0) {
        if (ftruncate(fd, static_cast<off_t>(sizeof(World))) != 0) {
            close(fd);
            *err = "ftruncate failed";
            return nullptr;
        }
    } else if (static_cast<std::size_t>(st.st_size) != sizeof(World)) {
        close(fd);
        *err = "shared memory from another version; run 'ms2mm clean' first";
        return nullptr;
    }
    void* p = mmap(nullptr, sizeof(World), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) {
        *err = "mmap failed";
        return nullptr;
    }
    auto* w = static_cast<World*>(p);
    std::uint32_t expected = 0;
    if (w->init_state.compare_exchange_strong(expected, 1u, std::memory_order_acq_rel)) {
        new (p) World;  // trivial members keep their (zero) bytes
        initialise(w);
    } else {
        for (int i = 0; i < 1000 && w->init_state.load(std::memory_order_acquire) != 2u; ++i) {
            usleep(1000);
        }
        if (w->init_state.load(std::memory_order_acquire) != 2u) {
            munmap(p, sizeof(World));
            *err = "shared memory initialisation did not finish; run 'ms2mm clean'";
            return nullptr;
        }
    }
    if (w->magic.load() != kWorldMagic || w->version.load() != kWorldVersion ||
        w->size.load() != sizeof(World)) {
        munmap(p, sizeof(World));
        *err = "shared memory from another version; run 'ms2mm clean' first";
        return nullptr;
    }
    return w;
}

void close_world(World* w) {
    if (w != nullptr) {
        munmap(static_cast<void*>(w), sizeof(World));
    }
}

bool unlink_world() { return shm_unlink(kWorldShmName) == 0; }

// --------------------------------------------------------------- health ----

void health_started(World& w, Role r, int priority) {
    RoleHealth& h = w.health[static_cast<unsigned>(r)];
    h.pid.store(static_cast<std::int32_t>(getpid()), std::memory_order_relaxed);
    h.priority.store(priority, std::memory_order_relaxed);
    h.beat_ns.store(mono_ns(), std::memory_order_relaxed);
    h.state.store(1u, std::memory_order_release);
}

void health_beat(World& w, Role r) {
    w.health[static_cast<unsigned>(r)].beat_ns.store(mono_ns(), std::memory_order_release);
}

void health_priority(World& w, Role r, int priority) {
    w.health[static_cast<unsigned>(r)].priority.store(priority, std::memory_order_release);
}

}  // namespace ms2mm::app
