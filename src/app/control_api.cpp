// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "control_api.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

#include "cell_layout.hpp"

namespace ms2mm::app {

namespace {

bool same(const char* a, const char* b) { return a != nullptr && std::strcmp(a, b) == 0; }

bool on_off(const char* s, std::uint32_t& out) {
    if (same(s, "on")) {
        out = 1;
        return true;
    }
    if (same(s, "off")) {
        out = 0;
        return true;
    }
    return false;
}

// A coordinate in metres: a finite number inside the floor area the person
// model accepts (the request packs millimetres into 16 signed bits).
bool parse_metres(const char* s, double& out) {
    if (s == nullptr || *s == '\0') {
        return false;
    }
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (end == s || *end != '\0' || !std::isfinite(v) || std::fabs(v) > 10.0) {
        return false;
    }
    out = v;
    return true;
}

}  // namespace

const char* to_string(CtlResult r) {
    switch (r) {
        case CtlResult::Ok: return "ok";
        case CtlResult::BadCommand: return "bad command";
        case CtlResult::UnknownScenario: return "unknown scenario";
        case CtlResult::OutOfRange: return "value out of range";
    }
    return "?";
}

CtlResult apply_ctl(World& w, const char* what, const char* a, const char* b) {
    std::uint32_t flag = 0;
    if (same(what, "scenario")) {
        const cell::Scenario* sc = a != nullptr ? cell::find_scenario(a) : nullptr;
        if (sc == nullptr) {
            return CtlResult::UnknownScenario;
        }
        for (int i = 0; i < cell::scenario_count(); ++i) {
            if (&cell::scenario(i) == sc) {
                request_scenario(w.control, static_cast<unsigned>(i));
            }
        }
        return CtlResult::Ok;
    }
    if (same(what, "person")) {
        double x = 0.0;
        double y = 0.0;
        if (!parse_metres(a, x) || !parse_metres(b, y)) {
            return CtlResult::OutOfRange;
        }
        request_person_target(w.control, x, y);
        return CtlResult::Ok;
    }
    if (same(what, "home")) {
        const Vec2 h = cell::person_home();
        request_person_target(w.control, h.x, h.y);
        return CtlResult::Ok;
    }
    if (same(what, "stop")) {
        request_person_stop(w.control);
        return CtlResult::Ok;
    }
    if (same(what, "mode") && (same(a, "correct") || same(a, "naive"))) {
        const Mode m = same(a, "naive") ? Mode::Naive : Mode::Correct;
        w.control.mode.store(static_cast<std::uint32_t>(m), std::memory_order_release);
        return CtlResult::Ok;
    }
    if (same(what, "load") && on_off(a, flag)) {
        w.control.load_on.store(flag, std::memory_order_release);
        log_event(w.events, Role::Hub, EventCode::LoadChanged, static_cast<std::int32_t>(flag));
        return CtlResult::Ok;
    }
    if (same(what, "public") && on_off(a, flag)) {
        w.control.public_mode.store(flag, std::memory_order_release);
        return CtlResult::Ok;
    }
    if (same(what, "reset")) {
        request_reset(w.control);
        return CtlResult::Ok;
    }
    return CtlResult::BadCommand;
}

}  // namespace ms2mm::app
