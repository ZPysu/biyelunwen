#ifndef PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_
#define PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace pure_pursuit_controller
{
struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct PursuitParameters
{
  double wheelbase{0.4};
  double max_steer{0.5236};
  double target_speed{0.5};
  double lookahead_offset{0.3};
  double lookahead_gain{0.6};
  double min_lookahead{0.3};
  double max_lookahead{0.9};
  double slowdown_distance{0.6};
  double goal_tolerance{0.15};
};

inline bool finite_point(const Point2D & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y);
}

inline double lookahead_distance(double speed, const PursuitParameters & parameters)
{
  if (!std::isfinite(speed)) {
    return parameters.min_lookahead;
  }
  const double scaled = parameters.lookahead_offset + parameters.lookahead_gain * std::abs(speed);
  return std::clamp(scaled, parameters.min_lookahead, parameters.max_lookahead);
}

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

inline bool interpolate_lookahead(
  const std::vector<Point2D> & path, std::size_t start_index,
  double lookahead, Point2D & target)
{
  if (path.empty() || start_index >= path.size() || !std::isfinite(lookahead) || lookahead <= 0.0) {
    return false;
  }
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
        target = current;
        return true;
      }
      const double ratio = std::clamp(
        (lookahead - previous_distance) / (current_distance - previous_distance), 0.0, 1.0);
      target.x = previous.x + ratio * (current.x - previous.x);
      target.y = previous.y + ratio * (current.y - previous.y);
      return finite_point(target);
    }
    previous = current;
    previous_distance = current_distance;
  }

  target = path.back();
  return finite_point(target);
}
}  // namespace pure_pursuit_controller

#endif  // PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_CORE_HPP_
