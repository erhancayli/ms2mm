// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the world as JSON, for the web panel.
//
//  * format_cell_json: what does not change while running (geometry of the
//    cell, scenarios, the design budget of the running profile).
//  * format_status_json: the live state. It carries design values and
//    counts, never measured timing (public-mode rule, README notice 3), so
//    it is the same whether public mode is on or off.
#pragma once

#include <cstddef>

#include "world.hpp"

namespace ms2mm::app {

std::size_t format_cell_json(const World& w, char* buf, std::size_t size);
std::size_t format_status_json(const World& w, char* buf, std::size_t size);

}  // namespace ms2mm::app
