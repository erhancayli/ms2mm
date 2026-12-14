// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "selftest.hpp"

#include <cmath>
#include <cstdio>
#include <string_view>

#include "cell_layout.hpp"
#include "reference_sim.hpp"
#include "ssm.hpp"

namespace ms2mm::app {

namespace {

constexpr std::int64_t kSec = 1'000'000'000;

struct Tally {
    int passed = 0;
    int failed = 0;
    void check(bool ok, const char* name, const char* detail) {
        std::printf("%s  %-46s %s\n", ok ? "PASS" : "FAIL", name, detail);
        (ok ? passed : failed) += 1;
    }
};

struct Outcome {
    SimMetrics m;
    Zone final_zone = Zone::FailSafe;
};

Outcome run_scenario(const char* id, std::uint64_t seed, bool safety, std::int64_t warmup_ns,
                     std::int64_t run_ns, std::int64_t outage_from = -1,
                     std::int64_t outage_to = -1) {
    SimConfig cfg;
    cfg.seed = seed;
    cfg.safety_enabled = safety;
    cfg.outage_from_ns = outage_from;
    cfg.outage_to_ns = outage_to;
    ReferenceSim sim(cfg);
    sim.place_person(cell::person_home());
    sim.run_for(warmup_ns);
    if (id != nullptr) {
        const cell::Scenario* sc = cell::find_scenario(id);
        if (sc != nullptr) {
            sim.play(sc->steps, sc->n_steps);
        }
    }
    sim.run_for(run_ns);
    return Outcome{sim.metrics(), sim.zone()};
}

}  // namespace

int run_selftest(bool verbose) {
    Tally t;
    char buf[160];

    // 1. Worked example (Wang et al., arXiv:2607.22877v5, Sec. 4.1).
    const double sp = separation_with_person_speed(1.6, 1.0, 1.0, cell::worked_example_params()).s_p;
    std::snprintf(buf, sizeof buf, "S_p = %.2f m (expected 1.90 m)", sp);
    t.check(std::fabs(sp - 1.90) < 1e-9, "worked example of the separation equation", buf);

    // 2. Approach-speed rule, all three branches.
    SsmParams p;
    p.reaction_time_s = 0.12;
    p.intrusion_m = 0.28;
    p.human_uncert_m = 0.0;
    p.robot_uncert_m = 0.0;
    const SsmBreakdown floor = protective_separation(0.0, 0.0, p);
    p.reaction_time_s = 0.05;
    p.intrusion_m = 0.10;
    const SsmBreakdown hand = protective_separation(0.0, 0.0, p);
    const SsmBreakdown walk = protective_separation(1.0, 1.0, cell::guard_config(cell::budget()).ssm);
    std::snprintf(buf, sizeof buf, "hand %.2f m, walk %.3f m, floor %.2f m", hand.s_p, walk.s_p,
                  floor.s_p);
    t.check(hand.approach == Approach::Hand && walk.approach == Approach::Walk &&
                floor.approach == Approach::Floor && std::fabs(floor.s_p - 0.5) < 1e-12,
            "ISO 13855 approach-speed rule (3 branches)", buf);

    // 3. Every millisecond is a millimetre (here: 2.6 mm per ms).
    SsmParams q = cell::guard_config(cell::budget()).ssm;
    const double a = protective_separation(1.0, 1.0, q).s_p;
    q.reaction_time_s += 0.001;
    const double b = protective_separation(1.0, 1.0, q).s_p;
    std::snprintf(buf, sizeof buf, "+1 ms -> +%.1f mm", (b - a) * 1000.0);
    t.check(std::fabs((b - a) * 1000.0 - 2.6) < 1e-9, "every millisecond is a millimetre", buf);

    // 4. Closed-loop scenarios: never touch the person while moving.
    struct Case {
        const char* id;
        const char* name;
    };
    const Case cases[] = {
        {"pallet-change", "pallet change: stop before contact, resume"},
        {"observer", "observer: slow down, keep working"},
        {"fast-approach", "fast approach: stop before contact"},
        {"walk-by", "walk-by: no contact"},
    };
    for (const Case& c : cases) {
        const Outcome o = run_scenario(c.id, 7, true, 4 * kSec, 20 * kSec);
        bool ok = o.m.contact_ticks_moving == 0;
        if (std::string_view(c.id) == "pallet-change") {
            ok = ok && o.m.protective_stops >= 1 && o.final_zone == Zone::Green;
        }
        if (std::string_view(c.id) == "observer") {
            ok = ok && o.m.protective_stops == 0 && o.m.time_in_zone_ns[1] > 0;
        }
        std::snprintf(buf, sizeof buf, "contact while moving: %s, protective stops: %u",
                      o.m.contact_ticks_moving == 0 ? "none" : "YES", o.m.protective_stops);
        t.check(ok, c.name, buf);
    }

    // 5. Many noise seeds.
    int clean_runs = 0;
    for (std::uint64_t seed = 1; seed <= 8; ++seed) {
        const Outcome o = run_scenario("pallet-change", seed, true,
                                       static_cast<std::int64_t>(2 + seed % 5) * kSec, 14 * kSec);
        clean_runs += o.m.contact_ticks_moving == 0 ? 1 : 0;
    }
    std::snprintf(buf, sizeof buf, "%d of 8 runs without contact while moving", clean_runs);
    t.check(clean_runs == 8, "pallet change across noise seeds", buf);

    // 6. Guardian silent for 300 ms: fail-safe stop, then recovery.
    const Outcome out = run_scenario(nullptr, 3, true, 0, 20 * kSec, 8 * kSec, 8 * kSec + 300'000'000);
    std::snprintf(buf, sizeof buf, "robot fail-safe stops: %u, back to green: %s",
                  out.m.robot_failsafe, out.final_zone == Zone::Green ? "yes" : "no");
    t.check(out.m.robot_failsafe == 1 && out.final_zone == Zone::Green &&
                out.m.contact_ticks_moving == 0,
            "guardian outage: fail-safe stop and recovery", buf);

    // 7. Negative control: without the safety function the same scenario
    //    does produce contact, so the checks above are meaningful.
    const Outcome neg = run_scenario("pallet-change", 7, false, 2 * kSec, 14 * kSec);
    std::snprintf(buf, sizeof buf, "contact while moving without safety: %s",
                  neg.m.contact_ticks_moving > 0 ? "yes (expected)" : "no");
    t.check(neg.m.contact_ticks_moving > 0, "negative control (safety disabled)", buf);

    std::printf("\n%d of %d checks passed%s\n", t.passed, t.passed + t.failed,
                verbose ? " (simulated time; nothing about the OS is measured)" : "");
    return t.failed == 0 ? 0 : 1;
}

}  // namespace ms2mm::app
