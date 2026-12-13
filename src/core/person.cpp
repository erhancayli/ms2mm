// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "person.hpp"

#include <algorithm>
#include <cmath>

namespace ms2mm {

void PersonModel::teleport(Vec2 p) {
    stop();
    pos_ = p;
    target_ = p;
}

void PersonModel::walk_to(Vec2 target, double speed_mps) {
    scripted_ = false;
    n_script_ = 0;
    target_ = target;
    speed_ = std::clamp(speed_mps, 0.0, kMaxSpeed);
    moving_ = speed_ > 0.0;
}

bool PersonModel::play(const PersonStep* steps, int n) {
    if (steps == nullptr || n <= 0 || n > kMaxSteps) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        script_[static_cast<std::size_t>(i)] = steps[i];
    }
    n_script_ = n;
    next_ = 0;
    dwell_left_ = 0.0;
    moving_ = false;
    scripted_ = true;
    return true;
}

void PersonModel::stop() {
    scripted_ = false;
    n_script_ = 0;
    moving_ = false;
    vel_ = Vec2{};
}

void PersonModel::step(double dt_s, PersonBlocker blocker, void* user) {
    if (!(dt_s > 0.0)) {
        return;
    }
    if (scripted_ && !moving_) {
        if (dwell_left_ > 0.0) {
            dwell_left_ -= dt_s;
            vel_ = Vec2{};
            return;
        }
        if (next_ >= n_script_) {
            scripted_ = false;
            vel_ = Vec2{};
            return;
        }
        const PersonStep& st = script_[static_cast<std::size_t>(next_)];
        target_ = st.target;
        speed_ = std::clamp(st.speed_mps, 0.0, kMaxSpeed);
        moving_ = speed_ > 0.0;
        if (!moving_) {
            pos_ = st.target;  // zero speed means "be there"
            dwell_left_ = st.dwell_s;
            ++next_;
            vel_ = Vec2{};
            return;
        }
    }
    if (!moving_) {
        vel_ = Vec2{};
        return;
    }
    const Vec2 d = target_ - pos_;
    const double dist = norm(d);
    const double reach = speed_ * dt_s;
    const bool arrives = dist <= reach;
    const Vec2 next = arrives ? target_ : pos_ + (reach / dist) * d;
    if (blocker != nullptr && blocker(pos_, next, user)) {
        // Blocked: stay here and treat it as the end of this walk.
        vel_ = Vec2{};
        moving_ = false;
        if (scripted_) {
            dwell_left_ = script_[static_cast<std::size_t>(next_)].dwell_s;
            ++next_;
        }
        return;
    }
    vel_ = (1.0 / dt_s) * (next - pos_);
    pos_ = next;
    if (arrives) {
        moving_ = false;
        if (scripted_) {
            dwell_left_ = script_[static_cast<std::size_t>(next_)].dwell_s;
            ++next_;
        }
    }
}

std::uint64_t Rng::next_u64() {
    s_ ^= s_ >> 12;
    s_ ^= s_ << 25;
    s_ ^= s_ >> 27;
    return s_ * 0x2545F4914F6CDD1Dull;
}

double Rng::uniform01() {
    return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);  // 2^53
}

Vec2 random_in_disc(Rng& rng, double radius) {
    const double r = radius * std::sqrt(rng.uniform01());
    const double a = 2.0 * 3.14159265358979323846 * rng.uniform01();
    return Vec2{r * std::cos(a), r * std::sin(a)};
}

}  // namespace ms2mm
