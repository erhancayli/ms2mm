// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "plant.hpp"

#include <algorithm>

#include "cell.hpp"
#include "cell_layout.hpp"

namespace ms2mm {

PlantConfig default_plant_config() {
    PlantConfig c;
    c.arm = cell::arm();
    c.person_radius_m = cell::kPersonRadius;
    c.peak_speed_mps = cell::kPeakSpeed;
    c.dwell_s = cell::kDwell;
    c.governor = cell::governor(cell::guard_config(cell::budget()));
    c.person_start = cell::person_home();
    return c;
}

CellPlant::CellPlant(const PlantConfig& cfg)
    : cfg_(cfg), person_(cfg.person_start, cfg.person_radius_m) {
    Vec2 places[cell::kPalletSlots];
    for (int i = 0; i < cell::kPalletSlots; ++i) {
        places[i] = cell::pallet_slot(i);
    }
    ok_ = traj_.build(cfg_.arm, cell::pick_point(), places, cell::kPalletSlots, cfg_.peak_speed_mps,
                      cfg_.dwell_s);
}

bool CellPlant::blocked(Vec2 from, Vec2 to, void* self) {
    // The person stops 2 cm short of the arm, but may always step away from it.
    const auto* p = static_cast<const CellPlant*>(self);
    constexpr double kKeepOut = 0.02;
    const JointPos q = p->traj_.position();
    const double c_to = arm_person_clearance(p->cfg_.arm, q, to, p->cfg_.person_radius_m);
    if (c_to >= kKeepOut) {
        return false;
    }
    const double c_from = arm_person_clearance(p->cfg_.arm, q, from, p->cfg_.person_radius_m);
    return c_to < c_from;
}

void CellPlant::step_person(double dt_s) {
    person_.step(dt_s, &CellPlant::blocked, this);
}

void CellPlant::step_robot(double dt_s, double target_fraction) {
    if (!ok_ || !(dt_s > 0.0)) {
        return;
    }
    const double v_now = traj_.nominal_peak_speed_now();
    const double v_next = traj_.nominal_peak_speed_after(dt_s, s_);
    s_ = govern_speed_fraction(s_, target_fraction, v_now, v_next, dt_s, cfg_.governor);
    placements_ += traj_.advance(dt_s, s_);

    last_clearance_ =
        arm_person_clearance(cfg_.arm, traj_.position(), person_.position(), cfg_.person_radius_m);
    min_clearance_ = std::min(min_clearance_, last_clearance_);
    const double speed = fastest_speed();
    if (last_clearance_ < 0.0 && speed > 1e-3) {
        ++contact_ticks_;
        max_contact_speed_ = std::max(max_contact_speed_, speed);
    }
}

}  // namespace ms2mm
