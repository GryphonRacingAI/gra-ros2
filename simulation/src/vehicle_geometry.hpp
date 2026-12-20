#pragma once

#include <cmath>

namespace simulation_vehicle {

// Keep these consistent with models/vehicle/ads_dv.xacro.
constexpr double kWheelbase = 1.534;
constexpr double kSteeringPivotWidth = 0.9435;
constexpr double kSteeringJointLimit = 0.424250477138;

inline double bicycleSteeringLimit() {
  return std::atan(kWheelbase / (kWheelbase / std::tan(kSteeringJointLimit)
                               + kSteeringPivotWidth / 2.0));
}

inline double bicycleSteeringAngle(double left, double right) {
  const double tl = std::tan(left);
  const double tr = std::tan(right);
  const double sum = tl + tr;
  return std::fabs(sum) < 1e-9 ? 0.0 : std::atan(2.0 * tl * tr / sum);
}

}  // namespace simulation_vehicle
