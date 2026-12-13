// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: human-readable status of the shared world (used by "ms2mm status"
// and later by the resource manager). In public mode it contains no measured
// timing at all: only states, counts and design values.
#pragma once

#include <cstddef>

#include "world.hpp"

namespace ms2mm::app {

// Writes a status report into buf (always NUL-terminated). Returns the length.
std::size_t format_status(const World& w, char* buf, std::size_t size);

// Recent events, newest last.
std::size_t format_events(const World& w, char* buf, std::size_t size, unsigned max_events);

}  // namespace ms2mm::app
