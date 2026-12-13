// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "status.hpp"

#include <cstdarg>
#include <cstdio>

#include "budget.hpp"
#include "cell_layout.hpp"
#include "guard_logic.hpp"
#include "ssm.hpp"

namespace ms2mm::app {

namespace {

class Writer {
public:
    Writer(char* buf, std::size_t size) : buf_(buf), size_(size) {
        if (size_ > 0) {
            buf_[0] = '\0';
        }
    }
    void put(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
        if (len_ + 1 >= size_) {
            return;
        }
        va_list ap;
        va_start(ap, fmt);
        const int n = std::vsnprintf(buf_ + len_, size_ - len_, fmt, ap);
        va_end(ap);
        if (n > 0) {
            len_ += static_cast<std::size_t>(n);
            if (len_ >= size_) {
                len_ = size_ - 1;
            }
        }
    }
    std::size_t len() const { return len_; }

private:
    char* buf_;
    std::size_t size_;
    std::size_t len_ = 0;
};

const char* zone_label(std::uint32_t z) {
    switch (static_cast<Zone>(z)) {
        case Zone::Green: return "GREEN  (full speed)";
        case Zone::Yellow: return "YELLOW (reduced speed)";
        case Zone::Red: return "RED    (protective stop)";
        case Zone::FailSafe: return "FAIL-SAFE STOP (simulation)";
    }
    return "?";
}

constexpr std::int64_t kAliveNs = 1'000'000'000;

}  // namespace

std::size_t format_status(const World& w, char* buf, std::size_t size) {
    Writer o(buf, size);
    const std::int64_t now = mono_ns();
    const bool pub = w.control.public_mode.load() != 0u;
    const auto mode = static_cast<Mode>(w.control.mode.load());

    o.put("ms2mm  mode: %s   AI-like load: %s   public mode: %s\n", mode_name(mode),
          w.control.load_on.load() != 0u ? "on" : "off", pub ? "on" : "off");

    o.put("processes:");
    for (unsigned i = 0; i < kRoleCount; ++i) {
        const RoleHealth& h = w.health[i];
        if (h.state.load() == 0u) {
            continue;
        }
        const bool alive = now - h.beat_ns.load() < kAliveNs;
        o.put("  %s[pid %d, prio %d, %s]", role_name(static_cast<Role>(i)), h.pid.load(),
              h.priority.load(), alive ? "ok" : "silent");
    }
    o.put("\n");

    const ReactionBudget b =
        cell::budget(static_cast<cell::BudgetProfile>(w.control.budget_profile.load()));
    o.put("reaction budget (design, %s profile): detect %lld ms + decide %lld ms + robot %lld ms = T_r %lld ms\n",
          cell::profile_name(static_cast<cell::BudgetProfile>(w.control.budget_profile.load())),
          static_cast<long long>(b.detect_ns / 1'000'000), static_cast<long long>(b.decide_ns / 1'000'000),
          static_cast<long long>(b.robot_ns / 1'000'000), static_cast<long long>(b.total_ns() / 1'000'000));

    GuardianState g{};
    if (w.guardian.read(g)) {
        o.put("zone: %s   speed %.0f %%   allowed %.0f %%\n", zone_label(g.zone), g.speed * 100.0,
              g.allowed * 100.0);
        if (g.min_clearance < 1e6) {
            o.put("separation %.2f m   protective distance S_p %.2f m (%s rule)   +1 ms = +%.1f mm\n",
                  g.min_clearance, g.s_p, to_string(static_cast<Approach>(g.approach)), g.mm_per_ms);
        }
        o.put("  S_p = v_h(T_r+T_s) + v_r T_r + S_s + C+Z = %.2f + %.2f + %.2f + %.2f\n", g.s_h,
              g.s_r, g.s_s, g.c_z);
        o.put("reaction budget: %s   (misses so far: %u)\n",
              g.budget_ok != 0u ? "kept" : "MISSED", g.budget_misses);
        o.put("guardian: protective stops %u, fail-safe stops %u, restarts %u\n",
              g.protective_stops, g.failsafe_stops, g.restarts);
        if (!pub) {
            o.put("[internal only, do not publish] guardian work per sample: last %.1f us, max %.1f us\n",
                  g.work_ns_last / 1000.0, g.work_ns_max / 1000.0);
            o.put("[internal only, do not publish] late decisions %u, sample gaps %u, oldest sample at decision %.1f ms\n",
                  g.late_decisions, g.sample_gaps, g.age_ns_max / 1e6);
        }
    } else {
        o.put("guardian: no data yet\n");
    }

    RobotState r{};
    if (w.robot.read(r)) {
        o.put("robot: boxes placed %d   speed %.0f %%   fail-safe stops %u   %s\n", r.placements,
              r.s * 100.0, r.failsafe_stops, r.failsafe_latched != 0u ? "[fail-safe latched]" : "");
        o.put("person: (%.2f, %.2f) m   %s   contact while moving: %s\n", r.person_x, r.person_y,
              r.scenario_active != 0u ? "scenario running" : "standing / manual",
              r.contact_ticks == 0u ? "never" : "YES (bug!)");
    } else {
        o.put("robot: no data yet\n");
    }
    return o.len();
}

std::size_t format_events(const World& w, char* buf, std::size_t size, unsigned max_events) {
    Writer o(buf, size);
    const std::uint64_t head = w.events.head();
    const std::uint64_t first = head > max_events ? head - max_events : 0u;
    for (std::uint64_t i = first; i < head; ++i) {
        Event e;
        if (!w.events.read(i, e)) {
            continue;
        }
        const auto code = static_cast<EventCode>(e.code);
        o.put("#%llu %-9s %s", static_cast<unsigned long long>(i + 1u),
              role_name(static_cast<Role>(e.role)), event_name(code));
        switch (code) {
            case EventCode::ZoneChanged:
                o.put(" -> %s (%s)", to_string(static_cast<Zone>(e.a)),
                      to_string(static_cast<StopCause>(e.b)));
                break;
            case EventCode::BudgetMissed:
                o.put(" (%s)", e.b == 1 ? "sensor silent" : to_string(static_cast<BudgetEvent>(e.a)));
                break;
            case EventCode::ModeChanged:
                o.put(" -> %s", mode_name(static_cast<Mode>(e.a)));
                break;
            case EventCode::ScenarioStarted:
                o.put(" %s", cell::scenario(e.a).id);
                break;
            case EventCode::LoadChanged:
                o.put(" -> %s", e.a != 0 ? "on" : "off");
                break;
            case EventCode::RobotFailSafe:
                o.put(" (#%d)", e.a);
                break;
            case EventCode::RoleStarted:
                o.put(" (pid %d)", e.a);
                break;
            case EventCode::RoleExited:
            case EventCode::RoleRestarted:
                // logged by the supervisor; b names the role it concerns
                o.put(" %s (pid %d)", role_name(static_cast<Role>(e.b)), e.a);
                break;
            default:
                break;
        }
        o.put("\n");
    }
    return o.len();
}

}  // namespace ms2mm::app
