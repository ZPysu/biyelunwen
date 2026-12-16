#ifndef PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_
#define PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_

// ============================================================================
// 文件：pure_pursuit_core.hpp
// 功能：Pure Pursuit 路径跟踪的纯数学核心，不含 ROS 依赖。
//
// 算法几何（后轴参考点、车辆坐标系下）：
//   设预瞄目标点在车辆坐标系中的坐标为 (x, y)（x 向前、y 向左），
//   由三点几何可得圆弧曲率：
//     kappa = 2*y / (x^2 + y^2)
//   再由阿克曼自行车模型换算前轮转角：
//     delta = atan(L * kappa)          L 为轴距
//   并限幅到 [-max_steer, max_steer]。
//
// 预瞄距离采用速度自适应：
//   Ld = clamp(lookahead_offset + lookahead_gain*|v|, min, max)
// 速度越快预瞄越远，可抑制转向振荡、提高高速稳定性。
//
// 终点处理：距离终点 < slowdown_distance 时线性降速，
// 进入 goal_tolerance 后输出停车（速度 0）。
// ============================================================================

#include <algorithm>
#include "veh_model_description/limits.hpp"
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace pure_pursuit_controller
{
/// 二维平面点（车辆坐标系或路径坐标系，由调用方约定）。
struct Point2D
{
  double x{0.0};  ///< 横坐标（m）
  double y{0.0};  ///< 纵坐标（m）
};

/// Pure Pursuit 可调参数集合，默认值对应本项目的阿克曼小车。
struct PursuitParameters
{
  double wheelbase{inspection_vehicle::nominal::wheelbase};          ///< 轴距 L（m）
  double max_steer{inspection_vehicle::max_center()};       ///< 最大等效中心转角（rad）
  double target_speed{0.5};       ///< 巡航目标速度（m/s）
  double lookahead_offset{0.3};   ///< 预瞄距离常数项（m）
  double lookahead_gain{0.6};     ///< 预瞄距离速度增益（s）
  double min_lookahead{0.3};      ///< 预瞄距离下限（m）
  double max_lookahead{0.9};      ///< 预瞄距离上限（m）
  double slowdown_distance{0.6};  ///< 开始终点减速的距离（m）
  double goal_tolerance{0.15};    ///< 停车判定半径（m）
};

/// 判断点坐标是否为有限值。
inline bool finite_point(const Point2D & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y);
}

/// 速度自适应预瞄距离：Ld = clamp(L0 + k*|v|, Lmin, Lmax)。
/// @param speed      当前速度（m/s，取绝对值）
/// @param parameters 参数集合
inline double lookahead_distance(double speed, const PursuitParameters & parameters)
{
  if (!std::isfinite(speed)) {
    return parameters.min_lookahead;
  }
  const double scaled = parameters.lookahead_offset + parameters.lookahead_gain * std::abs(speed);
  return std::clamp(scaled, parameters.min_lookahead, parameters.max_lookahead);
}

/// 根据车辆坐标系下的预瞄目标点计算前轮转角。
///
/// 曲率：kappa = 2*y / (x^2 + y^2)
/// 转角：delta = atan(L * kappa)，并限幅到 ±max_steer。
/// 目标点过近（距离平方 <= 1e-9）时返回 0，避免除零。
///
/// @param target_x,target_y 预瞄目标点坐标（车辆坐标系，m）
/// @param parameters        参数集合（用到 wheelbase 与 max_steer）
inline double steering_angle(
  double target_x, double target_y, const PursuitParameters & parameters)
{
  if (!std::isfinite(target_x) || !std::isfinite(target_y)) {
    return 0.0;
  }
  const double squared_distance = target_x * target_x + target_y * target_y;
  if (squared_distance <= 1e-9) {
    return 0.0;
  }
  const double curvature = 2.0 * target_y / squared_distance;
  const double steering = std::atan(parameters.wheelbase * curvature);
  if (!std::isfinite(steering)) {
    return 0.0;
  }
  return std::clamp(steering, -parameters.max_steer, parameters.max_steer);
}

/// 终点接近段速度规划。
///   - 距离 <= goal_tolerance：输出 0（停车）；
///   - 距离 >= slowdown_distance：输出巡航速度；
///   - 中间区间：按距离线性插值 v = v_target * d / slowdown_distance。
/// @param distance_to_goal 当前到终点的距离（m）
/// @param parameters       参数集合
inline double approach_speed(double distance_to_goal, const PursuitParameters & parameters)
{
  if (!std::isfinite(distance_to_goal) || distance_to_goal <= parameters.goal_tolerance) {
    return 0.0;
  }
  if (distance_to_goal >= parameters.slowdown_distance) {
    return parameters.target_speed;
  }
  return parameters.target_speed * distance_to_goal / parameters.slowdown_distance;
}

/// 在路径中查找距车辆（原点）最近的点索引。
/// 从 start_index 开始向后搜索，保证只前进不回退（避免路径自交时跳变）。
/// 距离采用到原点的平方距离比较，省去开方。
///
/// @param path        车辆坐标系下的路径点序列
/// @param start_index 搜索起始索引（通常为上一帧的最近点）
/// @return 最近点索引；路径为空时返回 0
inline std::size_t nearest_point_index(
  const std::vector<Point2D> & path, std::size_t start_index)
{
  if (path.empty()) {
    return 0;
  }
  start_index = std::min(start_index, path.size() - 1);
  std::size_t nearest = start_index;
  double nearest_squared_distance = std::numeric_limits<double>::infinity();
  for (std::size_t index = start_index; index < path.size(); ++index) {
    if (!finite_point(path[index])) {
      continue;
    }
    const double squared_distance =
      path[index].x * path[index].x + path[index].y * path[index].y;
    if (squared_distance < nearest_squared_distance) {
      nearest_squared_distance = squared_distance;
      nearest = index;
    }
  }
  return nearest;
}

/// 沿路径按预瞄距离插值出预瞄目标点。
///
/// 从 start_index 起沿路径前移，累计到最近点距离达到 lookahead 时：
///   - 若恰好落在某个路径点上，直接取该点；
///   - 若跨越两个路径点之间，按距离比例线性插值，使预瞄点连续变化，
///     避免离散路径点造成的转角阶跃。
/// 路径总长度不足 lookahead 时取最后一个点。
///
/// @param path        路径点序列（车辆坐标系）
/// @param start_index 起始索引（最近点）
/// @param lookahead   预瞄距离（m）
/// @param target      输出：预瞄目标点
/// @return 是否成功得到有限值目标点
inline bool interpolate_lookahead(
  const std::vector<Point2D> & path, std::size_t start_index,
  double lookahead, Point2D & target)
{
  if (path.empty() || start_index >= path.size() || !std::isfinite(lookahead) || lookahead <= 0.0) {
    return false;
  }
  // 预校验路径点有效性，任一非法点则放弃本次控制
  for (const auto & point : path) {
    if (!finite_point(point)) {
      return false;
    }
  }

  Point2D previous = path[start_index];
  double previous_distance = std::hypot(previous.x, previous.y);
  for (std::size_t index = start_index; index < path.size(); ++index) {
    const Point2D & current = path[index];
    const double current_distance = std::hypot(current.x, current.y);
    if (current_distance >= lookahead) {
      if (index == start_index || current_distance <= previous_distance + 1e-9) {
        // 最近点本身已超过预瞄距离，直接以其为目标
        target = current;
        return true;
      }
      // 在 previous 与 current 之间按弧长比例线性插值
      const double ratio = std::clamp(
        (lookahead - previous_distance) / (current_distance - previous_distance), 0.0, 1.0);
      target.x = previous.x + ratio * (current.x - previous.x);
      target.y = previous.y + ratio * (current.y - previous.y);
      return finite_point(target);
    }
    previous = current;
    previous_distance = current_distance;
  }

  // 路径剩余长度不足预瞄距离，取终点
  target = path.back();
  return finite_point(target);
}
}  // namespace pure_pursuit_controller

#endif  // PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_