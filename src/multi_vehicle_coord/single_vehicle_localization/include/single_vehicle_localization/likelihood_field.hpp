#ifndef SINGLE_VEHICLE_LOCALIZATION__LIKELIHOOD_FIELD_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__LIKELIHOOD_FIELD_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace single_vehicle_localization
{

class LikelihoodField
{
public:
  bool set_map(
    std::size_t width, std::size_t height, double resolution,
    double origin_x, double origin_y, const std::vector<int8_t> & occupancy,
    double max_distance)
  {
    if (width == 0 || height == 0 || resolution <= 0.0 ||
      occupancy.size() != width * height || max_distance <= 0.0)
    {
      return false;
    }
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_x_ = origin_x;
    origin_y_ = origin_y;
    max_distance_ = max_distance;
    distances_.assign(width_ * height_, max_distance_);

    using QueueItem = std::pair<double, std::size_t>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;
    for (std::size_t index = 0; index < occupancy.size(); ++index) {
      if (occupancy[index] < 0 || occupancy[index] >= 65) {
        distances_[index] = 0.0;
        queue.emplace(0.0, index);
      }
    }
    const int dx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const int dy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    while (!queue.empty()) {
      const auto [distance, index] = queue.top();
      queue.pop();
      if (distance > distances_[index]) {
        continue;
      }
      const int x = static_cast<int>(index % width_);
      const int y = static_cast<int>(index / width_);
      for (int neighbor = 0; neighbor < 8; ++neighbor) {
        const int nx = x + dx[neighbor];
        const int ny = y + dy[neighbor];
        if (nx < 0 || ny < 0 || nx >= static_cast<int>(width_) || ny >= static_cast<int>(height_)) {
          continue;
        }
        const double step = (dx[neighbor] == 0 || dy[neighbor] == 0) ? resolution_ :
          resolution_ * std::sqrt(2.0);
        const double candidate = std::min(max_distance_, distance + step);
        const std::size_t target = static_cast<std::size_t>(ny) * width_ + nx;
        if (candidate < distances_[target]) {
          distances_[target] = candidate;
          queue.emplace(candidate, target);
        }
      }
    }
    ready_ = true;
    return true;
  }

  double distance_at(double x, double y) const
  {
    if (!ready_) {
      return max_distance_;
    }
    const int map_x = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int map_y = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (map_x < 0 || map_y < 0 || map_x >= static_cast<int>(width_) ||
      map_y >= static_cast<int>(height_))
    {
      return std::numeric_limits<double>::infinity();
    }
    return distances_[static_cast<std::size_t>(map_y) * width_ + map_x];
  }

  double beam_log_likelihood(
    double endpoint_x, double endpoint_y, double range_max,
    double sigma_hit, double z_hit, double z_rand) const
  {
    const double distance = distance_at(endpoint_x, endpoint_y);
    if (!std::isfinite(distance)) {
      return std::log(1e-12);
    }
    const double safe_sigma = std::max(1e-3, sigma_hit);
    const double probability = z_hit * std::exp(
      -distance * distance / (2.0 * safe_sigma * safe_sigma)) +
      z_rand / std::max(1e-3, range_max);
    return std::log(std::max(1e-12, probability));
  }

  bool ready() const {return ready_;}

private:
  std::size_t width_{0};
  std::size_t height_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double max_distance_{2.0};
  bool ready_{false};
  std::vector<double> distances_;
};

}  // namespace single_vehicle_localization

#endif  // SINGLE_VEHICLE_LOCALIZATION__LIKELIHOOD_FIELD_HPP_
