// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the simulated person (seen from above as a disc) and a small,
// deterministic random generator for sensor noise.
//
// The simulated person never moves faster than kMaxSpeed, the walking speed
// the separation calculation assumes. A real person can move faster; the
// standards handle that with the 2.0 m/s first pass of the approach rule.
#pragma once

#include <array>
#include <cstdint>

#include "vec2.hpp"

namespace ms2mm {

struct PersonStep {
    Vec2 target;
    double speed_mps = 1.2;  // walking speed toward the target
    double dwell_s = 0.0;    // time to stay at the target before the next step
};

// Optional check used while walking: returns true if moving from 'from' to
// 'to' would walk into an obstacle (the simulated person does not walk into a
// standing robot arm; the robot moving into the person is what we detect).
using PersonBlocker = bool (*)(Vec2 from, Vec2 to, void* user);

class PersonModel {
public:
    static constexpr int kMaxSteps = 16;
    static constexpr double kMaxSpeed = 1.6;  // m/s

    explicit PersonModel(Vec2 start = Vec2{}, double radius_m = 0.25)
        : pos_(start), target_(start), radius_(radius_m) {}

    void teleport(Vec2 p);                        // place instantly, stop moving
    void walk_to(Vec2 target, double speed_mps);  // manual target, cancels a script
    bool play(const PersonStep* steps, int n);    // scripted path (copied)
    void stop();                                  // stand still, cancel everything
    // Advances by dt. A blocked step counts as arriving where the person is.
    void step(double dt_s, PersonBlocker blocker = nullptr, void* user = nullptr);

    Vec2 position() const { return pos_; }
    Vec2 velocity() const { return vel_; }
    double radius() const { return radius_; }
    bool scripted() const { return scripted_; }
    bool idle() const { return !scripted_ && !moving_; }

private:
    Vec2 pos_;
    Vec2 vel_;
    Vec2 target_;
    double speed_ = 0.0;
    bool moving_ = false;
    std::array<PersonStep, kMaxSteps> script_{};
    int n_script_ = 0;
    int next_ = 0;
    double dwell_left_ = 0.0;
    bool scripted_ = false;
    double radius_;
};

// xorshift64* generator: tiny, deterministic, good enough for simulated noise.
class Rng {
public:
    explicit Rng(std::uint64_t seed = 0x9E3779B97F4A7C15ull) : s_(seed ? seed : 1ull) {}
    std::uint64_t next_u64();
    double uniform01();  // [0, 1)

private:
    std::uint64_t s_;
};

// Uniform random point inside a disc of the given radius (centred at 0).
Vec2 random_in_disc(Rng& rng, double radius);

}  // namespace ms2mm
