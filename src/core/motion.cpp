// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "motion.hpp"

#include <algorithm>
#include <cmath>

namespace ms2mm {

double smooth_step(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
}

double smooth_step_rate(double u) {
    u = std::clamp(u, 0.0, 1.0);
    const double w = u * (1.0 - u);
    return 30.0 * w * w;
}

double govern_speed_fraction(double s_now, double s_target, double v_nom_now, double v_nom_next,
                             double dt_s, const GovernorLimits& lim) {
    if (!(s_target >= 0.0)) {
        s_target = 0.0;  // NaN or negative: stop
    }
    s_target = std::min(s_target, 1.0);
    s_now = std::clamp(s_now, 0.0, 1.0);
    if (s_target == s_now) {
        return s_now;
    }
    constexpr double kStanding = 1e-6;  // m/s
    const double v_now = s_now * v_nom_now;
    if (s_target < s_now) {
        // Brake: the fastest point may slow down by at most decel * dt.
        if (v_nom_next <= kStanding) {
            return s_target;
        }
        const double v_floor = std::max(0.0, v_now - lim.decel_mps2 * dt_s);
        return std::max(s_target, std::min(s_now, v_floor / v_nom_next));
    }
    // Speed up: the fastest point may gain at most accel * dt.
    if (v_nom_next <= kStanding) {
        return s_target;
    }
    const double v_ceiling = v_now + lim.accel_mps2 * dt_s;
    return std::min(s_target, std::max(s_now, v_ceiling / v_nom_next));
}

// ---------------------------------------------------------------------------

bool PalletTrajectory::build(const ArmGeometry& g, Vec2 pick, const Vec2* places, int n_places,
                             double peak_speed_mps, double dwell_s, int elbow) {
    n_segments_ = 0;
    cur_ = Cursor{};
    if (places == nullptr || n_places <= 0 || n_places > kMaxPlaces || !(peak_speed_mps > 0.0) ||
        !(dwell_s >= 0.0)) {
        return false;
    }
    geom_ = g;

    JointPos q_pick;
    if (!inverse_kinematics(g, pick, elbow, q_pick)) {
        return false;
    }

    constexpr double kMinMove = 0.2;    // s
    constexpr double kMinDwell = 1e-3;  // s
    const double dwell = std::max(dwell_s, kMinDwell);

    auto make_move = [&](JointPos from, JointPos to, int place) {
        Segment s;
        s.kind = Kind::Move;
        s.from = from;
        s.delta = JointPos{wrap_angle(to.q1 - from.q1), wrap_angle(to.q2 - from.q2)};
        s.place = place;
        // Peak fastest-point speed of this move when it takes 1 s.
        double peak = 0.0;
        constexpr int kSamples = 64;
        for (int k = 0; k <= kSamples; ++k) {
            const double u = static_cast<double>(k) / kSamples;
            const double h = smooth_step(u);
            const double r = smooth_step_rate(u);
            const JointPos q{s.from.q1 + s.delta.q1 * h, s.from.q2 + s.delta.q2 * h};
            const JointVel dq{s.delta.q1 * r, s.delta.q2 * r};
            peak = std::max(peak, max_point_speed(g, q, dq));
        }
        s.duration_s = std::max(kMinMove, peak / peak_speed_mps);
        return s;
    };
    auto make_dwell = [&](JointPos at, int place, bool completes) {
        Segment s;
        s.kind = Kind::Dwell;
        s.from = at;
        s.delta = JointPos{0.0, 0.0};
        s.duration_s = dwell;
        s.place = place;
        s.completes_place = completes;
        return s;
    };

    JointPos current = q_pick;
    int n = 0;
    for (int i = 0; i < n_places; ++i) {
        JointPos q_place;
        if (!inverse_kinematics(g, places[i], elbow, q_place)) {
            n_segments_ = 0;
            return false;
        }
        segs_[static_cast<std::size_t>(n++)] = make_dwell(current, i, false);  // grip at the conveyor
        Segment out = make_move(current, q_place, i);
        current = JointPos{out.from.q1 + out.delta.q1, out.from.q2 + out.delta.q2};
        segs_[static_cast<std::size_t>(n++)] = out;
        segs_[static_cast<std::size_t>(n++)] = make_dwell(current, i, true);  // release on the pallet
        Segment back = make_move(current, q_pick, i);
        current = JointPos{back.from.q1 + back.delta.q1, back.from.q2 + back.delta.q2};
        segs_[static_cast<std::size_t>(n++)] = back;
    }
    n_segments_ = n;
    return true;
}

int PalletTrajectory::step_cursor(Cursor& c, double tau) const {
    int completed = 0;
    int guard = 0;
    while (tau > 0.0 && guard++ < 4 * kMaxSegments) {
        const Segment& sg = segs_[static_cast<std::size_t>(c.seg)];
        const double left = (1.0 - c.u) * sg.duration_s;
        if (tau < left) {
            c.u += tau / sg.duration_s;
            tau = 0.0;
        } else {
            tau -= left;
            c.u = 0.0;
            if (sg.completes_place) {
                ++completed;
            }
            c.seg = (c.seg + 1) % n_segments_;
        }
    }
    return completed;
}

JointPos PalletTrajectory::position_at(const Cursor& c) const {
    const Segment& sg = segs_[static_cast<std::size_t>(c.seg)];
    if (sg.kind == Kind::Dwell) {
        return sg.from;
    }
    const double h = smooth_step(c.u);
    return JointPos{sg.from.q1 + sg.delta.q1 * h, sg.from.q2 + sg.delta.q2 * h};
}

JointVel PalletTrajectory::velocity_at(const Cursor& c) const {
    const Segment& sg = segs_[static_cast<std::size_t>(c.seg)];
    if (sg.kind == Kind::Dwell) {
        return JointVel{0.0, 0.0};
    }
    const double r = smooth_step_rate(c.u) / sg.duration_s;
    return JointVel{sg.delta.q1 * r, sg.delta.q2 * r};
}

int PalletTrajectory::advance(double dt_s, double s) {
    if (n_segments_ == 0 || !(dt_s > 0.0) || !(s > 0.0)) {
        return 0;
    }
    return step_cursor(cur_, dt_s * std::min(s, 1.0));
}

JointPos PalletTrajectory::position() const {
    return n_segments_ > 0 ? position_at(cur_) : JointPos{};
}

JointVel PalletTrajectory::nominal_velocity() const {
    return n_segments_ > 0 ? velocity_at(cur_) : JointVel{};
}

double PalletTrajectory::nominal_peak_speed_now() const {
    if (n_segments_ == 0) {
        return 0.0;
    }
    return max_point_speed(geom_, position_at(cur_), velocity_at(cur_));
}

double PalletTrajectory::nominal_peak_speed_after(double dt_s, double s) const {
    if (n_segments_ == 0) {
        return 0.0;
    }
    Cursor c = cur_;
    if (dt_s > 0.0 && s > 0.0) {
        step_cursor(c, dt_s * std::min(s, 1.0));
    }
    return max_point_speed(geom_, position_at(c), velocity_at(c));
}

int PalletTrajectory::place_index() const {
    if (n_segments_ == 0) {
        return -1;
    }
    return segs_[static_cast<std::size_t>(cur_.seg)].place;
}

}  // namespace ms2mm
