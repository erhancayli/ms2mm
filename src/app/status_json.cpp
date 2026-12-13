// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "status_json.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "budget.hpp"
#include "cell_layout.hpp"
#include "guard_logic.hpp"
#include "ssm.hpp"
#include "status.hpp"

namespace ms2mm::app {

namespace {

constexpr std::int64_t kAliveNs = 1'000'000'000;

class Json {
public:
    Json(char* buf, std::size_t size) : buf_(buf), size_(size) {
        if (size_ > 0) {
            buf_[0] = '\0';
        }
    }

    void raw(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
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

    // "key":
    void key(const char* k) {
        comma();
        raw("\"%s\":", k);
        first_ = true;  // the value that follows needs no comma
    }
    void num(const char* k, double v) {
        key(k);
        value(v);
    }
    void integer(const char* k, long long v) {
        key(k);
        raw("%lld", v);
        first_ = false;
    }
    void boolean(const char* k, bool v) {
        key(k);
        raw("%s", v ? "true" : "false");
        first_ = false;
    }
    void str(const char* k, const char* v) {
        key(k);
        string(v);
    }
    void value(double v) {
        comma();
        if (std::isfinite(v)) {
            raw("%.4f", v);
        } else {
            raw("null");
        }
        first_ = false;
    }
    void string(const char* s) {
        comma();
        raw("\"");
        for (const char* p = s != nullptr ? s : ""; *p != '\0'; ++p) {
            const auto c = static_cast<unsigned char>(*p);
            if (c == '"' || c == '\\') {
                raw("\\%c", c);
            } else if (c < 0x20) {
                raw("\\u%04x", c);
            } else {
                raw("%c", c);
            }
        }
        raw("\"");
        first_ = false;
    }
    void open(const char* k, char bracket) {
        if (k != nullptr) {
            key(k);
        } else {
            comma();
        }
        raw("%c", bracket);
        first_ = true;
    }
    void close(char bracket) {
        raw("%c", bracket);
        first_ = false;
    }
    std::size_t len() const { return len_; }

private:
    void comma() {
        if (!first_) {
            raw(",");
        }
        first_ = false;
    }

    char* buf_;
    std::size_t size_;
    std::size_t len_ = 0;
    bool first_ = true;
};

cell::BudgetProfile profile_of(const World& w) {
    return static_cast<cell::BudgetProfile>(w.control.budget_profile.load());
}

void put_budget(Json& j, const World& w) {
    const ReactionBudget b = cell::budget(profile_of(w));
    j.open("budget", '{');
    j.str("profile", cell::profile_name(profile_of(w)));
    j.integer("detect_ms", static_cast<long long>(b.detect_ns / 1'000'000));
    j.integer("decide_ms", static_cast<long long>(b.decide_ns / 1'000'000));
    j.integer("robot_ms", static_cast<long long>(b.robot_ns / 1'000'000));
    j.integer("t_r_ms", static_cast<long long>(b.total_ns() / 1'000'000));
    j.close('}');
}

void put_point(Json& j, const char* k, Vec2 p) {
    j.open(k, '[');
    j.value(p.x);
    j.value(p.y);
    j.close(']');
}

}  // namespace

std::size_t format_cell_json(const World& w, char* buf, std::size_t size) {
    Json j(buf, size);
    const ArmGeometry arm = cell::arm();
    const GuardConfig g = cell::guard_config(cell::budget(profile_of(w)));
    j.open(nullptr, '{');
    j.open("arm", '{');
    put_point(j, "base", arm.base);
    j.num("l1", arm.l1);
    j.num("l2", arm.l2);
    j.num("link_radius", arm.link_radius);
    j.close('}');
    put_point(j, "pick", cell::pick_point());
    j.open("pallet", '[');
    for (int i = 0; i < cell::kPalletSlots; ++i) {
        put_point(j, nullptr, cell::pallet_slot(i));
    }
    j.close(']');
    put_point(j, "person_home", cell::person_home());
    j.num("person_radius", cell::kPersonRadius);
    j.num("person_max_speed", PersonModel::kMaxSpeed);
    j.num("warning_margin", g.warning_margin_m);
    j.num("restart_hysteresis", g.restart_hysteresis_m);
    j.open("scenarios", '[');
    for (int i = 0; i < cell::scenario_count(); ++i) {
        j.open(nullptr, '{');
        j.str("id", cell::scenario(i).id);
        j.str("title", cell::scenario(i).title);
        j.close('}');
    }
    j.close(']');
    put_budget(j, w);
    j.close('}');
    return j.len();
}

std::size_t format_status_json(const World& w, char* buf, std::size_t size) {
    Json j(buf, size);
    const std::int64_t now = mono_ns();
    j.open(nullptr, '{');
    j.str("mode", mode_name(static_cast<Mode>(w.control.mode.load())));
    j.boolean("load", w.control.load_on.load() != 0u);
    j.boolean("public", w.control.public_mode.load() != 0u);
    put_budget(j, w);

    j.open("roles", '[');
    for (unsigned i = 0; i < kRoleCount; ++i) {
        const RoleHealth& h = w.health[i];
        if (h.pid.load() <= 0) {
            continue;  // never started
        }
        j.open(nullptr, '{');
        j.str("name", role_name(static_cast<Role>(i)));
        j.integer("pid", h.pid.load());
        j.integer("priority", h.priority.load());
        j.boolean("running", h.state.load() != 0u);
        j.boolean("alive", h.state.load() != 0u && now - h.beat_ns.load() < kAliveNs);
        j.integer("restarts", h.restarts.load());
        j.close('}');
    }
    j.close(']');

    const RoleHealth& rh = w.health[static_cast<unsigned>(Role::Robot)];
    RobotState r{};
    if (w.robot.read(r)) {
        j.open("robot", '{');
        j.boolean("alive", rh.state.load() != 0u && now - rh.beat_ns.load() < kAliveNs);
        j.num("q1", r.q1);
        j.num("q2", r.q2);
        j.num("speed", r.s);
        j.num("target", r.target);
        j.integer("boxes", r.placements);
        j.integer("place_index", r.place_index);
        j.boolean("failsafe", r.failsafe_latched != 0u);
        j.integer("failsafe_stops", r.failsafe_stops);
        j.integer("contact_while_moving", r.contact_ticks);
        j.num("true_clearance", r.true_clearance);
        j.open("person", '{');
        j.num("x", r.person_x);
        j.num("y", r.person_y);
        j.num("vx", r.person_vx);
        j.num("vy", r.person_vy);
        j.num("r", r.person_r);
        j.boolean("scripted", r.scenario_active != 0u);
        j.str("scenario", r.scenario_index >= 0 && r.scenario_index < cell::scenario_count()
                              ? cell::scenario(r.scenario_index).id
                              : "");
        j.close('}');
        j.close('}');
    }

    const RoleHealth& gh = w.health[static_cast<unsigned>(Role::Guardian)];
    GuardianState g{};
    if (w.guardian.read(g)) {
        j.open("guardian", '{');
        j.boolean("alive", gh.state.load() != 0u && now - gh.beat_ns.load() < kAliveNs);
        j.str("zone", to_string(static_cast<Zone>(g.zone)));
        j.str("cause", to_string(static_cast<StopCause>(g.cause)));
        j.num("speed", g.speed);
        j.num("allowed", g.allowed);
        j.num("clearance", g.min_clearance < 1e6 ? g.min_clearance : -1.0);
        j.integer("link", g.critical_link);
        j.num("link_t", g.critical_t);
        j.str("approach", to_string(static_cast<Approach>(g.approach)));
        j.num("v_h", g.v_h);
        j.num("v_r", g.v_r);
        j.num("t_r", g.t_r);
        j.num("t_s", g.t_s);
        j.num("s_h", g.s_h);
        j.num("s_r", g.s_r);
        j.num("s_s", g.s_s);
        j.num("c_z", g.c_z);
        j.num("s_p", g.s_p);
        j.num("mm_per_ms", g.mm_per_ms);
        j.boolean("budget_ok", g.budget_ok != 0u);
        j.integer("budget_misses", g.budget_misses);
        j.integer("protective_stops", g.protective_stops);
        j.integer("failsafe_stops", g.failsafe_stops);
        j.close('}');
    }

    // The same event lines as `ms2mm events`, newest last.
    char text[4096];
    format_events(w, text, sizeof text, 10);
    j.open("events", '[');
    char* line = text;
    while (*line != '\0') {
        char* nl = std::strchr(line, '\n');
        if (nl != nullptr) {
            *nl = '\0';
        }
        if (*line != '\0') {
            j.string(line);
        }
        if (nl == nullptr) {
            break;
        }
        line = nl + 1;
    }
    j.close(']');
    j.close('}');
    return j.len();
}

}  // namespace ms2mm::app
