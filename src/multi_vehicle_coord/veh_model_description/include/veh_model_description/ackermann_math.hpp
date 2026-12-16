#ifndef VEH_MODEL_DESCRIPTION__ACKERMANN_MATH_HPP_
#define VEH_MODEL_DESCRIPTION__ACKERMANN_MATH_HPP_

// ============================================================================
// 文件：ackermann_math.hpp
// 功能：阿克曼转角接口换算的纯数学函数（无 ROS 依赖）。
//
// /cmd_vel 和 Humble 驱动插件均使用转角（rad）。下式仅供运动学预测，
// 不可将其结果作为 /ackermann/cmd_vel.angular.z 发送给插件。
//   omega = v * tan(delta) / L
// 其中 v 为线速度，delta 为前轮转角，L 为轴距。
// ============================================================================

#include <algorithm>
#include "veh_model_description/limits.hpp"
#include <cmath>

namespace veh_model_description
{
/// 前轮转角 → 车体横摆角速度换算。
/// @param linear_velocity 线速度 v（m/s）
/// @param steering_angle  目标前轮转角 delta（rad），内部限幅到 ±max_steer
/// @param wheelbase       轴距 L（m，必须为正）
/// @param max_steer       最大前轮转角（rad）
/// @return 车体角速度 omega（rad/s）；输入非法或近零速时返回 0
inline double steering_to_yaw_rate(
  double linear_velocity, double steering_angle, double wheelbase,
  double max_steer = inspection_vehicle::max_center())
{
  if (!std::isfinite(linear_velocity) || !std::isfinite(steering_angle) ||
    !std::isfinite(wheelbase) || wheelbase <= 0.0)
  {
    return 0.0;
  }
  // 近零速时转向不产生位移，直接返回 0，避免除零/数值放大
  if (std::abs(linear_velocity) < 1e-3) {
    return 0.0;
  }
  const double bounded_steer = std::clamp(steering_angle, -max_steer, max_steer);
  // 自行车模型：omega = v * tan(delta) / L
  return linear_velocity * std::tan(bounded_steer) / wheelbase;
}
}

#endif