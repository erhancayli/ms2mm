// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: protective separation distance for speed and separation monitoring.
//
// Equation (ISO/TS 15066 speed and separation monitoring, in the constant-
// speed form used in the open literature, e.g. Marvel & Norcross 2017 and
// Pupa et al. 2021, see README "References"):
//
//   S_p = v_h * (T_r + T_s) + v_r * T_r + S_s + C + Z_d + Z_r
//
//   v_h  speed of the person toward the robot
//   v_r  directed speed of the robot point toward the person (>= 0)
//   T_r  reaction time of the whole chain (our design budget, budget.hpp)
//   T_s  robot stopping time
//   S_s  distance the robot point travels toward the person while stopping
//   C    intrusion distance; Z_d, Z_r position uncertainties of person/robot
//
// Stopping model (our modelling choice): the robot stops all joints together
// and its fastest point decelerates at a constant rate a. The stopping time
// is therefore T_s = v_max / a, and a point moving toward the person at v_r
// covers S_s = v_r * T_s / 2 while stopping. When v_r = v_max this is the
// familiar v^2 / (2a).
//
// Person speed: the approach-speed rule of ISO 13855 as summarised in public
// sources (NIST; Keyence): compute with 2.0 m/s; if the result is 0.5 m or
// more, compute again with 1.6 m/s; if that result is not above 0.5 m, use
// 0.5 m.
#pragma once

namespace ms2mm {

struct SsmParams {
    double reaction_time_s = 0.120;  // T_r (design budget, not a measurement)
    double decel_mps2 = 2.0;         // a, deceleration of the fastest robot point
    double intrusion_m = 0.20;       // C
    double human_uncert_m = 0.10;    // Z_d
    double robot_uncert_m = 0.03;    // Z_r

    bool approach_rule = true;            // apply the 2.0 / 1.6 m/s rule
    double human_speed_hand_mps = 2.0;    // first pass
    double human_speed_walk_mps = 1.6;    // second pass
    double rule_threshold_m = 0.5;        // switch point and floor of the rule
    double human_speed_fixed_mps = 1.6;   // used only when approach_rule is false
};

enum class Approach : unsigned char {
    Fixed,  // approach_rule disabled, fixed person speed
    Hand,   // first pass result below the threshold (2.0 m/s)
    Walk,   // second pass (1.6 m/s)
    Floor,  // second pass gave 0.5 m or less, the floor is used
};

const char* to_string(Approach a);

struct SsmBreakdown {
    double v_h = 0.0;    // m/s used for the person
    double v_r = 0.0;    // m/s directed robot speed
    double v_max = 0.0;  // m/s fastest robot point (sets T_s)
    double t_r = 0.0;    // s
    double t_s = 0.0;    // s
    double s_h = 0.0;    // m, person travel during T_r + T_s
    double s_r = 0.0;    // m, robot travel during T_r
    double s_s = 0.0;    // m, robot travel while stopping
    double c_z = 0.0;    // m, C + Z_d + Z_r
    double s_p = 0.0;    // m, protective separation distance
    Approach approach = Approach::Fixed;
};

bool ssm_params_valid(const SsmParams& p);

// The equation with an explicit person speed (no approach rule).
SsmBreakdown separation_with_person_speed(double v_h, double v_r, double v_max,
                                          const SsmParams& p);

// The equation with the person speed chosen by the approach rule
// (or the fixed speed when the rule is disabled).
SsmBreakdown protective_separation(double v_r, double v_max, const SsmParams& p);

// How much S_p grows per extra millisecond of reaction time, in mm per ms
// (numerically equal to v_h + v_r in m/s). Zero while the floor applies.
double mm_per_ms(const SsmBreakdown& b);

struct SpeedLimit {
    bool feasible = false;  // false: even a standing robot is too close
    double fraction = 0.0;  // largest speed override; may exceed 1 (no limit)
    Approach approach = Approach::Fixed;
};

// Largest speed override s >= 0 such that protective_separation(s * v_r_nom,
// s * v_max_nom) <= separation. v_r_nom and v_max_nom are the directed and
// fastest-point speeds the robot would have at 100 % override. Returns
// fraction = +infinity when the robot is not moving at all nominally.
SpeedLimit max_speed_fraction(double separation_m, double v_r_nom, double v_max_nom,
                              const SsmParams& p);

}  // namespace ms2mm
