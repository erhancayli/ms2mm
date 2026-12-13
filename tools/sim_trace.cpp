// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm developer tool (host only): runs one scenario in the reference
// simulation and prints a timeline. Model output only, no measurements.
//
//   build/host/sim_trace <scenario-id> [csv]
#include <cstdio>
#include <cstring>

#include "cell_layout.hpp"
#include "reference_sim.hpp"

using namespace ms2mm;

namespace {

struct TraceState {
    bool csv = false;
    Zone last_zone = Zone::FailSafe;
    bool first = true;
    std::int64_t last_print_ns = -1;
};

void on_row(const SimTraceRow& r, void* user) {
    auto* st = static_cast<TraceState*>(user);
    if (st->csv) {
        if ((r.t_ns / 2'000'000) % 5 == 0) {  // every 10 ms
            std::printf("%.3f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                        static_cast<double>(r.t_ns) * 1e-9, to_string(r.zone), r.speed_fraction,
                        r.target, r.allowed, r.clearance_m, r.required_m, r.v_dir,
                        r.true_clearance_m, r.person.x, r.person.y);
        }
        return;
    }
    const bool changed = st->first || r.zone != st->last_zone;
    const bool periodic = r.t_ns - st->last_print_ns >= 100'000'000;
    if (changed || (periodic && r.zone != Zone::Green)) {
        std::printf("%7.3f s  %-9s s=%.2f target=%.2f allowed=%.2f d=%.2f Sp=%.2f vdir=%.2f true=%.2f person=(%.2f,%.2f)%s\n",
                    static_cast<double>(r.t_ns) * 1e-9, to_string(r.zone), r.speed_fraction,
                    r.target, r.allowed, r.clearance_m, r.required_m, r.v_dir, r.true_clearance_m,
                    r.person.x, r.person.y, changed ? "  <- zone change" : "");
        st->last_print_ns = r.t_ns;
    }
    st->first = false;
    st->last_zone = r.zone;
}

}  // namespace

int main(int argc, char** argv) {
    const char* id = argc > 1 ? argv[1] : "pallet-change";
    TraceState st;
    st.csv = argc > 2 && std::strcmp(argv[2], "csv") == 0;
    const cell::Scenario* sc = cell::find_scenario(id);
    if (sc == nullptr) {
        std::fprintf(stderr, "unknown scenario '%s'\n", id);
        return 2;
    }
    ReferenceSim sim(SimConfig{});
    if (!sim.ok()) {
        std::fprintf(stderr, "invalid configuration\n");
        return 1;
    }
    sim.set_trace(&on_row, &st);
    if (st.csv) {
        std::printf("t,zone,s,target,allowed,d,Sp,vdir,true_d,px,py\n");
    }
    sim.place_person(cell::person_home());
    sim.run_for(4'000'000'000);
    sim.play(sc->steps, sc->n_steps);
    sim.run_for(16'000'000'000);
    const SimMetrics& m = sim.metrics();
    std::fprintf(stderr,
                 "placed=%d protective_stops=%u contact_while_moving=%d min_true_clearance=%.3f m\n",
                 m.placements, m.protective_stops, m.contact_ticks_moving, m.min_true_clearance_m);
    return 0;
}
