// Copyright 2026 hw_arm
// Licensed under the Apache License, Version 2.0
#pragma once

#include <algorithm>
#include <cmath>

namespace hw_arm_hardware {

// Additional joint-space torque for a slow J3 position trajectory. One pulse
// per observed stall; a stationary joint cannot repeatedly retrigger a pulse.
class J3Breakaway {
 public:
  void reset() { *this = J3Breakaway{}; }

  double update(double ref, double actual, double velocity, double dt) {
    constexpr double tick = 25.0 / 65535.0;  // rad per MIT position count
    constexpr double max_assist = 0.40;       // N m, additional to sliding friction
    constexpr double rise_rate = 1.5;         // N m/s
    constexpr double fall_rate = 4.0;         // N m/s
    const double lag = std::copysign(1.0, velocity) * (ref - actual);
    if (!std::isfinite(ref) || !std::isfinite(actual) || !std::isfinite(velocity) ||
        !(dt > 0.0 && dt <= 0.05) || std::abs(velocity) < 0.0005 ||
        std::abs(velocity) > 0.12 || std::abs(ref - actual) > 0.06) {
      reset();
      return 0.0;
    }
    const int dir = velocity > 0.0 ? 1 : -1;
    const double step = dir * (ref - last_ref_);
    if (dir != direction_ || step <= 0.0 || step > 0.12 * dt + tick) {
      reset();
      direction_ = dir;
      set_anchor(ref, actual);
      last_ref_ = ref;
      return 0.0;
    }
    last_ref_ = ref;
    elapsed_ += dt;
    const double travel = dir * (actual - anchor_actual_);
    const double advance = dir * (ref - anchor_ref_);
    if (phase_ == Phase::observe) {
      if (std::abs(travel) >= 1.5 * tick || lag <= 0.0) {
        set_anchor(ref, actual);
      } else if (elapsed_ >= 0.080 && advance >= 3 * tick &&
                 advance - travel >= 2 * tick && lag >= 3 * tick) {
        phase_ = Phase::assist;
        elapsed_ = 0.0;
      }
    }
    if (phase_ == Phase::assist) {
      if (std::abs(travel) >= 1.5 * tick || lag <= 0.0 || elapsed_ >= 0.45) {
        phase_ = Phase::release;
        // Rearm only after actual progress in the commanded direction.
      } else {
        torque_ = std::min(max_assist, torque_ + rise_rate * dt);
      }
    }
    if (phase_ == Phase::release) {
      torque_ = std::max(0.0, torque_ - fall_rate * dt);
      if (torque_ == 0.0 && travel >= 1.5 * tick) {
        phase_ = Phase::observe;
        set_anchor(ref, actual);
      }
    }
    return dir * torque_;
  }

 private:
  enum class Phase { observe, assist, release };
  void set_anchor(double ref, double actual) {
    anchor_ref_ = ref;
    anchor_actual_ = actual;
    elapsed_ = 0.0;
  }
  Phase phase_ = Phase::observe;
  int direction_ = 0;
  double anchor_ref_ = 0.0, anchor_actual_ = 0.0, last_ref_ = 0.0;
  double elapsed_ = 0.0, torque_ = 0.0;
};

}  // namespace hw_arm_hardware
