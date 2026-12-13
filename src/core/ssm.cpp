// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "ssm.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ms2mm {

const char* to_string(Approach a) {
    switch (a) {
        case Approach::Fixed: return "fixed";
        case Approach::Hand: return "hand";
        case Approach::Walk: return "walk";
        case Approach::Floor: return "floor";
    }
    return "?";
}

bool ssm_params_valid(const SsmParams& p) {
    const double values[] = {p.reaction_time_s,      p.decel_mps2,           p.intrusion_m,
                             p.human_uncert_m,       p.robot_uncert_m,       p.human_speed_hand_mps,
                             p.human_speed_walk_mps, p.rule_threshold_m,     p.human_speed_fixed_mps};
    for (double v : values) {
        if (!std::isfinite(v) || v < 0.0) {
            return false;
        }
    }
    // The rule's derivation (see max_speed_fraction) needs hand >= walk.
    return p.decel_mps2 > 0.0 && p.human_speed_hand_mps >= p.human_speed_walk_mps;
}

SsmBreakdown separation_with_person_speed(double v_h, double v_r, double v_max,
                                          const SsmParams& p) {
    SsmBreakdown b;
    b.v_h = v_h;
    b.v_r = std::max(0.0, v_r);         // directed speed: moving away counts as zero
    b.v_max = std::max(v_max, b.v_r);   // the fastest point is never slower than v_r
    b.t_r = p.reaction_time_s;
    b.t_s = b.v_max / p.decel_mps2;
    b.s_h = b.v_h * (b.t_r + b.t_s);
    b.s_r = b.v_r * b.t_r;
    b.s_s = 0.5 * b.v_r * b.t_s;
    b.c_z = p.intrusion_m + p.human_uncert_m + p.robot_uncert_m;
    b.s_p = b.s_h + b.s_r + b.s_s + b.c_z;
    b.approach = Approach::Fixed;
    return b;
}

SsmBreakdown protective_separation(double v_r, double v_max, const SsmParams& p) {
    if (!p.approach_rule) {
        return separation_with_person_speed(p.human_speed_fixed_mps, v_r, v_max, p);
    }
    SsmBreakdown first = separation_with_person_speed(p.human_speed_hand_mps, v_r, v_max, p);
    if (first.s_p < p.rule_threshold_m) {
        first.approach = Approach::Hand;
        return first;
    }
    SsmBreakdown second = separation_with_person_speed(p.human_speed_walk_mps, v_r, v_max, p);
    if (second.s_p <= p.rule_threshold_m) {
        second.s_p = p.rule_threshold_m;
        second.approach = Approach::Floor;
        return second;
    }
    second.approach = Approach::Walk;
    return second;
}

double mm_per_ms(const SsmBreakdown& b) {
    if (b.approach == Approach::Floor) {
        return 0.0;
    }
    return b.v_h + b.v_r;  // dS_p/dT_r in m/s, which equals mm per ms
}

SpeedLimit max_speed_fraction(double separation_m, double v_r_nom, double v_max_nom,
                              const SsmParams& p) {
    SpeedLimit lim;

    // With the approach rule, S_p(s) is continuous and non-decreasing in s,
    // so { s : S_p(s) <= d } is { s : S(s; 2.0) <= d } when d is below the
    // threshold and { s : S(s; 1.6) <= d } otherwise (hand >= walk needed).
    double v_h = p.human_speed_fixed_mps;
    lim.approach = Approach::Fixed;
    if (p.approach_rule) {
        if (separation_m < p.rule_threshold_m) {
            v_h = p.human_speed_hand_mps;
            lim.approach = Approach::Hand;
        } else {
            v_h = p.human_speed_walk_mps;
            lim.approach = Approach::Walk;
        }
    }

    if (std::isnan(separation_m) || !std::isfinite(v_r_nom) || !std::isfinite(v_max_nom)) {
        return lim;  // not feasible: treat bad input as unsafe
    }
    if (separation_m == std::numeric_limits<double>::infinity()) {
        lim.feasible = true;
        lim.fraction = std::numeric_limits<double>::infinity();
        return lim;
    }

    const double vr = std::max(0.0, v_r_nom);
    const double vm = std::max(v_max_nom, vr);
    const double t_r = p.reaction_time_s;
    const double cz = p.intrusion_m + p.human_uncert_m + p.robot_uncert_m;

    // S(s) = A s^2 + B s + (v_h T_r + C + Z) with A, B >= 0.
    const double qa = vr * vm / (2.0 * p.decel_mps2);
    const double qb = v_h * vm / p.decel_mps2 + vr * t_r;
    const double qc = v_h * t_r + cz - separation_m;

    if (!(qc <= 0.0)) {
        return lim;  // too close even for a standing robot (or NaN)
    }
    lim.feasible = true;
    if (qa <= 0.0 && qb <= 0.0) {
        lim.fraction = std::numeric_limits<double>::infinity();
        return lim;
    }
    // Positive root, written in a form that stays accurate when qc is near 0.
    const double disc = qb * qb - 4.0 * qa * qc;
    lim.fraction = (-2.0 * qc) / (qb + std::sqrt(disc));
    return lim;
}

}  // namespace ms2mm
