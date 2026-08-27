#ifndef VEH_MODEL_DESCRIPTION__ACKERMANN_MATH_HPP_
#define VEH_MODEL_DESCRIPTION__ACKERMANN_MATH_HPP_

#include <algorithm>
#include <cmath>

namespace veh_model_description
{
inline double steering_to_yaw_rate(
  double linear_velocity, double steering_angle, double wheelbase,
  double max_steer = 0.5236)
{
  if (!std::isfinite(linear_velocity) || !std::isfinite(steering_angle) ||
    !std::isfinite(wheelbase) || wheelbase <= 0.0)
  {
    return 0.0;
  }
  if (std::abs(linear_velocity) < 1e-3) {
    return 0.0;
  }
  const double bounded_steer = std::clamp(steering_angle, -max_steer, max_steer);
  return linear_velocity * std::tan(bounded_steer) / wheelbase;
}
}

#endif
