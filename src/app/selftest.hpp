// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: built-in self test. Runs the key checks of the core (worked
// example, approach rule, closed-loop scenarios on the reference model) on
// whatever machine the binary runs on, including the QNX target, and prints
// PASS / FAIL per check. Simulated time only; it measures nothing about the
// operating system.
#pragma once

namespace ms2mm::app {

// Returns 0 when every check passes.
int run_selftest(bool verbose);

}  // namespace ms2mm::app
