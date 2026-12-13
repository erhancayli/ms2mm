// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: entry points of the QNX process roles. Each runs until killed.
#pragma once

#include "world.hpp"

namespace ms2mm::qnx {

// Simulated robot controller and cell physics (arm + person), 500 Hz.
int run_robot(app::World& w);

// Simulated safety scanner, 100 Hz, sends samples to the guardian.
int run_scanner(app::World& w);

// The guardian: separation, zones, budget monitor, commands to the robot.
int run_guardian(app::World& w);

// Starts the roles, watches for process deaths, restarts what died.
// self_path is the path of this binary (argv[0]).
int run_supervisor(app::World& w, const char* self_path, bool with_load);

// AI-like CPU load (synthetic), enabled with "ms2mm ctl load on".
int run_load(app::World& w);

// Internal check of the machine (timer pulse gaps). Output never published.
int run_probe(int seconds, int priority);

}  // namespace ms2mm::qnx
