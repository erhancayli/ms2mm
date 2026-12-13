// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm web: a small HTTP/1.0 server for the operator panel (POSIX sockets,
// one connection at a time). It only reads the shared world and writes
// operator commands; it is not part of the safety chain and runs at the
// lowest priority of all roles.
//
//   GET  /             the panel (one self-contained page)
//   GET  /api/cell     geometry, scenarios, design budget (JSON)
//   GET  /api/status   live state (JSON, no measured timing)
//   POST /api/ctl?what=..&a=..&b=..   an operator command (see control_api.hpp)
//
// The panel has no login: it is meant for a target on a private network
// (for example a virtual machine reachable only from its host). Commands
// must carry the header "X-ms2mm: 1", which a page on another site cannot
// send without a CORS preflight that this server never grants.
#pragma once

#include "world.hpp"

namespace ms2mm::app {

inline constexpr int kWebDefaultPort = 8080;

// Serves until SIGINT / SIGTERM. Returns a process exit code.
int run_web(World& w, int port);

// The page served at "/".
const char* web_page();

}  // namespace ms2mm::app
