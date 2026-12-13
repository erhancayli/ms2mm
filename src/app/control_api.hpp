// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: operator commands, shared by the command line (ms2mm ctl ...) and
// the web panel, so both do exactly the same thing.
//
//   scenario <id>        play a scripted person scenario
//   person <x> <y>       the person walks to (x, y) metres
//   home                 the person walks back outside the cell
//   stop                 the person stops where they are
//   mode correct|naive   priorities of the safety chain
//   load on|off          the AI-like load
//   public on|off        hide / show internal timing in outputs
//   reset                operator reset
#pragma once

#include "world.hpp"

namespace ms2mm::app {

enum class CtlResult { Ok, BadCommand, UnknownScenario, OutOfRange };

const char* to_string(CtlResult r);

// a and b are the command's arguments (nullptr when absent).
CtlResult apply_ctl(World& w, const char* what, const char* a, const char* b);

}  // namespace ms2mm::app
