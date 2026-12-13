// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// Tests of the shared-world building blocks: sequence lock, event log and
// the packed control requests. Uses ordinary memory and threads.
#include <atomic>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

#include "cell_layout.hpp"
#include "protocol.hpp"
#include "selftest.hpp"
#include "testing.hpp"
#include "world.hpp"

using namespace ms2mm::app;

namespace {

struct Payload {
    std::int64_t a;
    std::int64_t b;  // always -a
    double c;        // always a * 0.5
    std::uint32_t d; // always (a & 0xFFFF)
    std::uint32_t pad;
};

struct WorldDeleter {
    void operator()(World* w) const { std::free(w); }
};

std::unique_ptr<World, WorldDeleter> make_world() {
    void* mem = std::calloc(1, sizeof(World));
    auto* w = static_cast<World*>(mem);
    init_world_in_place(w);
    return std::unique_ptr<World, WorldDeleter>(w);
}

}  // namespace

TEST_CASE(seqlock_basic_and_never_written) {
    auto* mem = static_cast<SeqLocked<Payload>*>(std::calloc(1, sizeof(SeqLocked<Payload>)));
    Payload out{};
    CHECK(!mem->read(out));  // never written
    mem->write(Payload{5, -5, 2.5, 5, 0});
    CHECK(mem->read(out));
    CHECK(out.a == 5 && out.b == -5 && out.d == 5u);
    CHECK(mem->version() == 2u);
    std::free(mem);
}

TEST_CASE(seqlock_repairs_after_dead_writer) {
    auto* mem = static_cast<SeqLocked<Payload>*>(std::calloc(1, sizeof(SeqLocked<Payload>)));
    mem->write(Payload{1, -1, 0.5, 1, 0});
    // Simulate a writer that died half-way: sequence left odd.
    reinterpret_cast<std::atomic<std::uint32_t>*>(mem)->store(3u);
    Payload out{};
    CHECK(!mem->read(out, 8));  // readers give up instead of spinning forever
    mem->write(Payload{2, -2, 1.0, 2, 0});
    CHECK(mem->read(out));
    CHECK(out.a == 2);
    CHECK((mem->version() & 1u) == 0u);
    std::free(mem);
}

TEST_CASE(seqlock_concurrent_readers_see_consistent_data) {
    auto* mem = static_cast<SeqLocked<Payload>*>(std::calloc(1, sizeof(SeqLocked<Payload>)));
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::atomic<long> good{0};
    std::thread writer([&] {
        for (std::int64_t i = 1; i <= 200000; ++i) {
            mem->write(Payload{i, -i, static_cast<double>(i) * 0.5,
                               static_cast<std::uint32_t>(i & 0xFFFF), 0});
        }
        stop = true;
    });
    std::vector<std::thread> readers;
    for (int r = 0; r < 3; ++r) {
        readers.emplace_back([&] {
            Payload p{};
            while (!stop) {
                if (mem->read(p)) {
                    const bool ok = p.b == -p.a && p.c == static_cast<double>(p.a) * 0.5 &&
                                    p.d == static_cast<std::uint32_t>(p.a & 0xFFFF);
                    if (ok) {
                        ++good;
                    } else {
                        ++bad;
                    }
                }
            }
        });
    }
    writer.join();
    for (auto& t : readers) {
        t.join();
    }
    CHECK(bad.load() == 0);
    CHECK(good.load() > 0);
    std::free(mem);
}

TEST_CASE(event_log_order_wrap_and_overwrite) {
    auto w = make_world();
    for (int i = 0; i < 200; ++i) {
        log_event(w->events, Role::Guardian, EventCode::ZoneChanged, i, 0);
    }
    CHECK(w->events.head() == 200u);
    Event e;
    CHECK(!w->events.read(0, e));  // overwritten (ring of 128)
    CHECK(w->events.read(199, e));
    CHECK(e.a == 199);
    CHECK(w->events.read(72, e));
    CHECK(e.a == 72);
    CHECK(!w->events.read(71, e));
    CHECK(!w->events.read(200, e));  // not written yet
}

TEST_CASE(event_log_many_writers) {
    auto w = make_world();
    std::vector<std::thread> ts;
    for (int t = 0; t < 4; ++t) {
        ts.emplace_back([&, t] {
            for (int i = 0; i < 1000; ++i) {
                log_event(w->events, Role::Robot, EventCode::BudgetMissed, t, i);
            }
        });
    }
    for (auto& t : ts) {
        t.join();
    }
    CHECK(w->events.head() == 4000u);
    int readable = 0;
    for (std::uint64_t i = 4000 - EventLog::kSlots; i < 4000; ++i) {
        Event e;
        if (w->events.read(i, e)) {
            ++readable;
            CHECK(e.code == static_cast<std::uint16_t>(EventCode::BudgetMissed));
            CHECK(e.a >= 0 && e.a < 4);
        }
    }
    CHECK(readable == static_cast<int>(EventLog::kSlots));
}

TEST_CASE(control_requests_round_trip) {
    auto w = make_world();
    CHECK(w->control.public_mode.load() == 1u);  // safe default
    CHECK(w->control.mode.load() == static_cast<std::uint32_t>(Mode::Correct));

    std::uint32_t seen = person_seq(w->control);
    PersonRequest req;
    CHECK(!poll_person(w->control, seen, req));
    request_person_target(w->control, 1.234, -2.5);
    CHECK(poll_person(w->control, seen, req));
    CHECK(!req.stop);
    CHECK_NEAR(req.x, 1.234, 1e-9);
    CHECK_NEAR(req.y, -2.5, 1e-9);
    CHECK(!poll_person(w->control, seen, req));  // only once
    request_person_stop(w->control);
    CHECK(poll_person(w->control, seen, req));
    CHECK(req.stop);
    request_person_target(w->control, 99.0, -99.0);  // clamped to +-32 m
    CHECK(poll_person(w->control, seen, req));
    CHECK_NEAR(req.x, 32.0, 1e-9);
    CHECK_NEAR(req.y, -32.0, 1e-9);

    std::uint32_t sseen = scenario_seq(w->control);
    unsigned idx = 99;
    CHECK(!poll_scenario(w->control, sseen, idx));
    request_scenario(w->control, 2);
    request_scenario(w->control, 3);  // the newest request wins
    CHECK(poll_scenario(w->control, sseen, idx));
    CHECK(idx == 3u);
}

TEST_CASE(role_names_and_priorities) {
    Role r = Role::Count;
    CHECK(role_from_name("guardian", r) && r == Role::Guardian);
    CHECK(!role_from_name("nobody", r));
    // Correct: the safety chain is above the AI-like load; naive: below it.
    CHECK(role_priority(Role::Guardian, Mode::Correct) > role_priority(Role::Load, Mode::Correct));
    CHECK(role_priority(Role::Scanner, Mode::Correct) > role_priority(Role::Load, Mode::Correct));
    CHECK(role_priority(Role::Guardian, Mode::Naive) < role_priority(Role::Load, Mode::Naive));
    CHECK(role_priority(Role::Scanner, Mode::Naive) < role_priority(Role::Load, Mode::Naive));
    // The simulated robot controller keeps its priority in both modes.
    CHECK(role_priority(Role::Robot, Mode::Naive) == role_priority(Role::Robot, Mode::Correct));
}

// The built-in checks pass with both budget profiles (closed-loop scenarios
// included): a larger budget changes the distances, not the outcomes.
TEST_CASE(selftest_passes_with_both_budget_profiles) {
    CHECK(ms2mm::app::run_selftest(false) == 0);
    ms2mm::cell::set_budget_profile(ms2mm::cell::BudgetProfile::DesktopVm);
    CHECK(ms2mm::app::run_selftest(false) == 0);
    ms2mm::cell::set_budget_profile(ms2mm::cell::BudgetProfile::RealTime);
}
