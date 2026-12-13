// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: robot motion for the simulated palletizing cell.
//
//  * PalletTrajectory: pick from a conveyor, place into a pallet grid, repeat.
//    Joint-space moves with a smooth quintic profile; the speed override s
//    scales time, so every joint velocity scales with s.
//  * govern_speed_fraction: changes s so the fastest robot point never
//    brakes or accelerates harder than the configured limits. Braking at the
//    design deceleration keeps the simulated stopping distance consistent
//    with the S_s term of the separation equation.
//  * DelayLine: fixed-size queue used to model the robot's reaction time.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "arm.hpp"

namespace ms2mm {

// ---------------------------------------------------------------------------
template <typename T, std::size_t N>
class DelayLine {
public:
    // Entries must be pushed in non-decreasing due time. Returns false when
    // full; the caller must treat that as a fault (and stop).
    bool push(std::int64_t due_ns, const T& value) {
        if (count_ == N) {
            return false;
        }
        buf_[(head_ + count_) % N] = Entry{due_ns, value};
        ++count_;
        return true;
    }

    // Removes every entry due at or before now. Returns true and the newest
    // removed value if at least one entry was due.
    bool pop_due(std::int64_t now_ns, T& out) {
        bool any = false;
        while (count_ > 0 && buf_[head_].due <= now_ns) {
            out = buf_[head_].value;
            head_ = (head_ + 1) % N;
            --count_;
            any = true;
        }
        return any;
    }

    void clear() { head_ = 0; count_ = 0; }
    std::size_t size() const { return count_; }
    static constexpr std::size_t capacity() { return N; }

private:
    struct Entry {
        std::int64_t due = 0;
        T value{};
    };
    std::array<Entry, N> buf_{};
    std::size_t head_ = 0;
    std::size_t count_ = 0;
};

// ---------------------------------------------------------------------------
struct GovernorLimits {
    double decel_mps2 = 2.0;  // braking of the fastest point (= a in the SSM equation)
    double accel_mps2 = 1.0;  // speeding up of the fastest point
};

// Next speed override after dt.
//   s_now        current override
//   s_target     override requested by the (delayed) command
//   v_nom_now    fastest-point speed at 100 % override at the current position
//   v_nom_next   the same at the position the robot will reach after dt
double govern_speed_fraction(double s_now, double s_target, double v_nom_now, double v_nom_next,
                             double dt_s, const GovernorLimits& lim);

// ---------------------------------------------------------------------------
class PalletTrajectory {
public:
    static constexpr int kMaxPlaces = 12;

    // Builds the cycle pick -> place[0] -> pick -> place[1] ... Move durations
    // are chosen so the fastest robot point peaks at peak_speed_mps.
    // Returns false if a point is out of reach or the input is invalid.
    bool build(const ArmGeometry& g, Vec2 pick, const Vec2* places, int n_places,
               double peak_speed_mps, double dwell_s, int elbow = 1);

    // Advances the motion by dt seconds at speed override s (0..1).
    // Returns the number of boxes placed during this step.
    int advance(double dt_s, double s);

    JointPos position() const;
    JointVel nominal_velocity() const;  // joint velocity at 100 % override

    // Fastest-point speed at 100 % override, now and after advancing by dt at s.
    double nominal_peak_speed_now() const;
    double nominal_peak_speed_after(double dt_s, double s) const;

    int segment_count() const { return n_segments_; }
    int place_index() const;  // pallet slot of the current or next placement
    bool built() const { return n_segments_ > 0; }

private:
    enum class Kind : unsigned char { Move, Dwell };
    struct Segment {
        Kind kind = Kind::Dwell;
        JointPos from;
        JointPos delta;           // joint change over the segment
        double duration_s = 1.0;  // at 100 % override
        bool completes_place = false;
        int place = -1;
    };
    struct Cursor {
        int seg = 0;
        double u = 0.0;  // progress within the segment, 0..1
    };

    // Moves a cursor forward by nominal time tau; returns completed places.
    int step_cursor(Cursor& c, double tau) const;
    JointPos position_at(const Cursor& c) const;
    JointVel velocity_at(const Cursor& c) const;

    static constexpr int kMaxSegments = 4 * kMaxPlaces;
    ArmGeometry geom_;
    std::array<Segment, kMaxSegments> segs_{};
    int n_segments_ = 0;
    Cursor cur_;
};

// Quintic smooth step h(u) = 10u^3 - 15u^4 + 6u^5 and its derivative.
double smooth_step(double u);
double smooth_step_rate(double u);

}  // namespace ms2mm
