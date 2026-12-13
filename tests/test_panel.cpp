// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// Tests of what the web panel relies on: the shared operator commands and
// the JSON documents (well formed, no measured timing).
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include "control_api.hpp"
#include "status_json.hpp"
#include "testing.hpp"
#include "web.hpp"
#include "world.hpp"

using namespace ms2mm::app;

namespace {

struct WorldDeleter {
    void operator()(World* w) const { std::free(w); }
};

std::unique_ptr<World, WorldDeleter> make_world() {
    auto* w = static_cast<World*>(std::calloc(1, sizeof(World)));
    init_world_in_place(w);
    return std::unique_ptr<World, WorldDeleter>(w);
}

// Structural check of a JSON text: brackets balance outside strings, strings
// close, no NaN or infinity slipped through, and no control characters.
bool json_well_formed(const std::string& s) {
    int depth = 0;
    bool in_str = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (static_cast<unsigned char>(c) < 0x20) {
            return false;
        }
        if (in_str) {
            if (c == '\\') {
                ++i;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') {
            in_str = true;
        } else if (c == '{' || c == '[') {
            ++depth;
        } else if (c == '}' || c == ']') {
            if (--depth < 0) {
                return false;
            }
        } else if (c == ',' && i + 1 < s.size() && (s[i + 1] == '}' || s[i + 1] == ']' || s[i + 1] == ',')) {
            return false;
        }
    }
    return depth == 0 && !in_str && !s.empty() && s.front() == '{' && s.back() == '}' &&
           s.find("nan") == std::string::npos && s.find("inf") == std::string::npos;
}

}  // namespace

TEST_CASE(ctl_commands_shared_by_cli_and_panel) {
    auto w = make_world();
    CHECK(apply_ctl(*w, "mode", "naive", nullptr) == CtlResult::Ok);
    CHECK(w->control.mode.load() == static_cast<std::uint32_t>(Mode::Naive));
    CHECK(apply_ctl(*w, "mode", "fast", nullptr) == CtlResult::BadCommand);
    CHECK(apply_ctl(*w, "load", "on", nullptr) == CtlResult::Ok);
    CHECK(w->control.load_on.load() == 1u);
    CHECK(apply_ctl(*w, "scenario", "observer", nullptr) == CtlResult::Ok);
    CHECK(apply_ctl(*w, "scenario", "nope", nullptr) == CtlResult::UnknownScenario);
    CHECK(apply_ctl(*w, "scenario", nullptr, nullptr) == CtlResult::UnknownScenario);

    const std::uint32_t seq0 = person_seq(w->control);
    CHECK(apply_ctl(*w, "person", "0.5", "1.25") == CtlResult::Ok);
    CHECK(person_seq(w->control) != seq0);
    std::uint32_t last = seq0;
    PersonRequest req;
    CHECK(poll_person(w->control, last, req));
    CHECK(!req.stop);
    CHECK_NEAR(req.x, 0.5, 1e-3);
    CHECK_NEAR(req.y, 1.25, 1e-3);
    CHECK(apply_ctl(*w, "person", "abc", "1") == CtlResult::OutOfRange);
    CHECK(apply_ctl(*w, "person", "1", nullptr) == CtlResult::OutOfRange);
    CHECK(apply_ctl(*w, "person", "nan", "1") == CtlResult::OutOfRange);
    CHECK(apply_ctl(*w, "person", "12", "1") == CtlResult::OutOfRange);
    CHECK(apply_ctl(*w, "person", "1.0x", "1") == CtlResult::OutOfRange);

    const std::uint32_t r0 = w->control.reset_seq.load();
    CHECK(apply_ctl(*w, "reset", nullptr, nullptr) == CtlResult::Ok);
    CHECK(w->control.reset_seq.load() != r0);
    CHECK(apply_ctl(*w, nullptr, nullptr, nullptr) == CtlResult::BadCommand);
    CHECK(apply_ctl(*w, "format-disk", nullptr, nullptr) == CtlResult::BadCommand);
}

TEST_CASE(panel_json_is_well_formed_and_carries_no_timing) {
    auto w = make_world();
    static char buf[16384];

    std::size_t n = format_cell_json(*w, buf, sizeof buf);
    std::string cell(buf, n);
    CHECK(json_well_formed(cell));
    CHECK(cell.find("\"scenarios\"") != std::string::npos);
    CHECK(cell.find("\"t_r_ms\":120") != std::string::npos);

    // Before any role has published anything.
    n = format_status_json(*w, buf, sizeof buf);
    CHECK(json_well_formed(std::string(buf, n)));

    // With states published, including an event whose text needs escaping.
    RobotState r{};
    r.q1 = 0.3;
    r.placements = 7;
    r.person_x = 0.1;
    r.person_y = 3.2;
    r.person_r = 0.25;
    r.scenario_index = 1;
    w->robot.write(r);
    GuardianState g{};
    g.zone = 1;
    g.min_clearance = 1e9;  // nobody seen yet
    g.s_p = 0.88;
    g.critical_link = -1;
    g.work_ns_last = 12345.0;  // internal timing: must never reach the JSON
    g.work_ns_max = 67890.0;
    g.age_ns_max = 4242424.0;
    w->guardian.write(g);
    health_started(*w, Role::Guardian, 60);
    log_event(w->events, Role::Guardian, EventCode::ZoneChanged, 1, 0);
    w->control.public_mode.store(0u);  // even with public mode off
    n = format_status_json(*w, buf, sizeof buf);
    const std::string st(buf, n);
    CHECK(json_well_formed(st));
    CHECK(st.find("\"boxes\":7") != std::string::npos);
    CHECK(st.find("\"zone\":\"yellow\"") != std::string::npos);
    CHECK(st.find("\"clearance\":-1.0000") != std::string::npos);
    CHECK(st.find("\"scenario\":\"observer\"") != std::string::npos);
    CHECK(st.find("12345") == std::string::npos);
    CHECK(st.find("67890") == std::string::npos);
    CHECK(st.find("4242") == std::string::npos);
    CHECK(st.find("work") == std::string::npos);
    CHECK(st.find("zone -> yellow") != std::string::npos);

    // A tiny buffer truncates but never overflows.
    char small[16];
    std::memset(small, 'x', sizeof small);
    const std::size_t m = format_status_json(*w, small, 8);
    CHECK(m < 8);
    CHECK(small[m] == '\0');
    CHECK(small[9] == 'x');
}

TEST_CASE(panel_page_is_self_contained) {
    const std::string page = web_page();
    CHECK(page.rfind("<!DOCTYPE html>", 0) == 0);
    CHECK(page.find("</html>") != std::string::npos);
    CHECK(page.find("/api/status") != std::string::npos);
    CHECK(page.find("X-ms2mm") != std::string::npos);
    // No external resources: the target may be offline.
    CHECK(page.find("http://") == std::string::npos);
    CHECK(page.find("https://") == std::string::npos);
    CHECK(page.find("Not a safety product") != std::string::npos);
}
