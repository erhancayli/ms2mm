// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: the simulated physical cell (robot arm + person) as one object.
// Used by the reference simulation and by the QNX robot process, so both run
// exactly the same physics:
//
//   step_person(dt)          the person walks (never into a standing arm)
//   step_robot(dt, target)   speed governor + trajectory, then ground-truth
//                            checks (clearance, contact while moving)
#pragma once

#include "arm.hpp"
#include "motion.hpp"
#include "person.hpp"

namespace ms2mm {

struct PlantConfig {
    ArmGeometry arm;
    double person_radius_m = 0.25;
    double peak_speed_mps = 1.0;
    double dwell_s = 0.3;
    GovernorLimits governor;
    Vec2 person_start;
};

PlantConfig default_plant_config();  // the cell of cell_layout.hpp

class CellPlant {
public:
    explicit CellPlant(const PlantConfig& cfg);

    bool ok() const { return ok_; }

    void step_person(double dt_s);
    void step_robot(double dt_s, double target_fraction);

    PersonModel& person() { return person_; }
    const PersonModel& person() const { return person_; }

    JointPos q() const { return traj_.position(); }
    JointVel dq_nominal() const { return traj_.nominal_velocity(); }
    JointVel dq_actual() const { return s_ * traj_.nominal_velocity(); }
    double speed_fraction() const { return s_; }
    double fastest_speed() const { return s_ * traj_.nominal_peak_speed_now(); }
    int place_index() const { return traj_.place_index(); }
    const PlantConfig& config() const { return cfg_; }

    // Ground truth, measured by the simulator itself (not by the guardian).
    int placements() const { return placements_; }
    double true_clearance_m() const { return last_clearance_; }
    double min_true_clearance_m() const { return min_clearance_; }
    int contact_ticks_moving() const { return contact_ticks_; }
    double max_speed_in_contact() const { return max_contact_speed_; }

private:
    static bool blocked(Vec2 from, Vec2 to, void* self);

    PlantConfig cfg_;
    bool ok_ = false;
    PalletTrajectory traj_;
    PersonModel person_;
    double s_ = 0.0;
    int placements_ = 0;
    double last_clearance_ = 1e9;
    double min_clearance_ = 1e9;
    int contact_ticks_ = 0;
    double max_contact_speed_ = 0.0;
};

}  // namespace ms2mm
