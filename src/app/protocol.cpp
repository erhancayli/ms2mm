// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "protocol.hpp"

#include <cstring>

namespace ms2mm::app {

namespace {
const char* const kRoleNames[kRoleCount] = {"supervisor", "robot", "scanner", "guardian",
                                            "hub",        "web",   "load"};
}

const char* role_name(Role r) {
    const unsigned i = static_cast<unsigned>(r);
    return i < kRoleCount ? kRoleNames[i] : "?";
}

bool role_from_name(const char* name, Role& out) {
    if (name == nullptr) {
        return false;
    }
    for (unsigned i = 0; i < kRoleCount; ++i) {
        if (std::strcmp(kRoleNames[i], name) == 0) {
            out = static_cast<Role>(i);
            return true;
        }
    }
    return false;
}

const char* mode_name(Mode m) { return m == Mode::Naive ? "naive" : "correct"; }

int role_priority(Role r, Mode m) {
    switch (r) {
        case Role::Scanner:
        case Role::Guardian:
            // Correct: the safety chain runs above everything else that works.
            // Naive: someone left it below the "important" AI job.
            return m == Mode::Naive ? 12 : 60;
        case Role::Robot: return 55;       // simulated robot controller + cell physics
        case Role::Supervisor: return 40;
        case Role::Hub: return 20;
        case Role::Load: return 15;        // the AI-like workload
        case Role::Web: return 10;
        case Role::Count: break;
    }
    return 10;
}

}  // namespace ms2mm::app
