#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "veh_model_description/profile.hpp"

namespace inspection_vehicle
{
// 单轮限角仅在几何边界换算一次。上层控制与定位均使用等效中心角。
inline double center_limit(double base, double front, double inner)
{
  if (!(base > 0 && front > 0 && inner > 0 && inner <= physical::inner_limit) ||
    !std::isfinite(base + front))
  {
    throw std::invalid_argument("无效轴距、前轮距或机械转角");
  }
  return std::atan(base / (base / std::tan(inner) + front / 2));
}

inline double max_center()
{
  return center_limit(physical::wheelbase, physical::front_track, physical::inner_limit);
}

inline double checked_center(double limit, double base)
{
  if (!(base > 0 && std::isfinite(base) && limit > 0 && std::isfinite(limit))) {
    throw std::invalid_argument("无效轴距或中心转角");
  }
  return std::min(limit, max_center());
}

// 限制最大外轮转速。前后轮距不同的车型也要分别检查两轴。
inline double speed_at_curvature(double k, double base, double front, double rear, double radius)
{
  const double outer_front = std::hypot(1.0 + front * std::abs(k) / 2, base * k);
  const double outer_rear = 1.0 + rear * std::abs(k) / 2;
  return std::min(physical::speed, radius * physical::wheel_rate /
    std::max(outer_front, outer_rear));
}

inline double command_limit(double steering)
{
  return speed_at_curvature(std::tan(steering) / nominal::wheelbase,
    nominal::wheelbase, nominal::front_track, nominal::rear_track, nominal::radius);
}
}  // namespace inspection_vehicle
