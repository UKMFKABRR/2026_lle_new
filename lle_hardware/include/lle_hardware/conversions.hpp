// Copyright 2026 UKM. BSD-3-Clause.
//
// Joint <-> EPOS4 unit conversions for one axis (EC 90 flat + optional gearbox).
// EPOS4 default units: position in increments (quadrature counts), velocity in rpm of the
// motor shaft, current in mA.

#ifndef LLE_HARDWARE__CONVERSIONS_HPP_
#define LLE_HARDWARE__CONVERSIONS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace lle_hardware
{

struct AxisScaling
{
  double counts_per_rev = 2048.0;   // encoder increments per motor revolution
  double gear_ratio = 1.0;          // motor revolutions per joint revolution
  double direction = 1.0;           // +1 / -1
  double position_offset = 0.0;     // joint angle (rad) at encoder zero
  double torque_constant = 0.0712;  // Nm/A
  double gear_efficiency = 1.0;

  double counts_to_joint_rad(int32_t counts) const
  {
    return direction * (static_cast<double>(counts) * 2.0 * M_PI / (counts_per_rev * gear_ratio)) +
           position_offset;
  }

  int32_t joint_rad_to_counts(double rad) const
  {
    const double c = direction * (rad - position_offset) * counts_per_rev * gear_ratio / (2.0 * M_PI);
    return static_cast<int32_t>(std::lround(c));
  }

  double motor_rpm_to_joint_rad_s(int32_t rpm) const
  {
    return direction * static_cast<double>(rpm) * 2.0 * M_PI / 60.0 / gear_ratio;
  }

  // Joint torque (Nm) produced by a motor current (mA)
  double current_ma_to_joint_nm(int32_t ma) const
  {
    return direction * static_cast<double>(ma) * 1e-3 * torque_constant * gear_ratio * gear_efficiency;
  }

  // Motor current (mA) for a joint torque (Nm), clamped to +-max_ma
  int32_t joint_nm_to_current_ma(double nm, double max_ma) const
  {
    const double denom = torque_constant * gear_ratio * gear_efficiency;
    if (denom <= 0.0) {
      return 0;
    }
    const double ma = std::clamp(direction * nm / denom * 1e3, -max_ma, max_ma);
    return static_cast<int32_t>(std::lround(ma));
  }
};

// Moves `current` towards `target` by at most max_step (used for velocity limiting).
inline double step_towards(double current, double target, double max_step)
{
  if (max_step <= 0.0) {
    return target;
  }
  return current + std::clamp(target - current, -max_step, max_step);
}

}  // namespace lle_hardware

#endif  // LLE_HARDWARE__CONVERSIONS_HPP_
