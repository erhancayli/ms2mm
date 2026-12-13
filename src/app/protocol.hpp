// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: process roles, priorities and the messages exchanged between them.
//
// Chain:  scanner --MsgSend(Sample)--> guardian --MsgSend(Command)--> robot
//
// Priorities: a QNX server thread receives a message at the priority of the
// sending thread (priority inheritance, the default for a channel). The
// scanner therefore sets the urgency of the whole chain: its priority travels
// with the sample through the guardian and on to the robot.
#pragma once

#include <cstdint>

namespace ms2mm::app {

// Names registered with name_attach() (visible under /dev/name/local).
inline constexpr const char* kGuardianName = "ms2mm_guardian";
inline constexpr const char* kRobotName = "ms2mm_robot";

// Message types start above the range reserved for system messages.
inline constexpr std::uint16_t kMsgBase = 0x2000;
inline constexpr std::uint16_t kMsgSample = kMsgBase + 1;
inline constexpr std::uint16_t kMsgCommand = kMsgBase + 2;
inline constexpr std::uint16_t kProtocolVersion = 1;

// Pulse codes (offsets from _PULSE_CODE_MINAVAIL).
inline constexpr int kPulseTick = 1;   // periodic timer
inline constexpr int kPulseWatch = 2;  // guardian's silence check
inline constexpr int kPulseDeath = 3;  // supervisor: a process died

// The AI-like load: synthetic bursts of heavy computation on every CPU,
// standing in for a periodic on-robot inference job (no real AI model).
inline constexpr std::int64_t kLoadPeriodNs = 2'000'000'000;
inline constexpr std::int64_t kLoadBurstNs = 80'000'000;

struct SampleMsg {
    std::uint16_t type = kMsgSample;
    std::uint16_t version = kProtocolVersion;
    std::uint32_t seq = 0;
    std::int64_t sample_ns = 0;  // CLOCK_MONOTONIC time of the measurement
    double x = 0.0;              // measured person position, m
    double y = 0.0;
    std::uint32_t present = 0;   // 0: nobody in the field
    std::uint32_t reserved = 0;
};

struct SampleReply {
    std::uint32_t zone = 0;
    std::uint32_t cause = 0;
    double speed_fraction = 0.0;
};

struct CommandMsg {
    std::uint16_t type = kMsgCommand;
    std::uint16_t version = kProtocolVersion;
    std::uint32_t seq = 0;
    std::int64_t sample_ns = 0;  // the sample this command is based on
    double speed_fraction = 0.0;
    std::uint32_t zone = 0;
    std::uint32_t reserved = 0;
};

struct CommandReply {
    std::int64_t accepted_ns = 0;
    std::uint32_t verdict = 0;  // 0 fresh, otherwise a BudgetEvent value
    std::uint32_t reserved = 0;
};

enum class Role : unsigned {
    Supervisor = 0,
    Robot,
    Scanner,
    Guardian,
    Hub,
    Web,
    Load,
    Count
};
inline constexpr unsigned kRoleCount = static_cast<unsigned>(Role::Count);

const char* role_name(Role r);
bool role_from_name(const char* name, Role& out);

enum class Mode : unsigned {
    Correct = 0,  // safety chain above the AI-like load
    Naive = 1,    // the mistake: safety chain below the load
};

const char* mode_name(Mode m);

// Thread priority of each role in each mode.
int role_priority(Role r, Mode m);

}  // namespace ms2mm::app
