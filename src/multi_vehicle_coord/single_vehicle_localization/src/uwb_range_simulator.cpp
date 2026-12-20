// 仅仿真测距节点读取世界型 odom。假定三车标签等高，均在后轴中心正上方。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include "veh_model_description/msg/uwb_range.hpp"

class UwbRangeSimulator final : public rclcpp::Node
{
  using Odom = nav_msgs::msg::Odometry;
  using Range = veh_model_description::msg::UwbRange;
  struct Point {double x, y;};
  using Track = std::map<int64_t, Point>;
  // 仿真时间 10 Hz，每个运动窗通常有两次机会取得一条新测距。
  static constexpr int64_t period = 100000000;

public:
  UwbRangeSimulator() : Node("uwb_range_simulator")
  {
    sigma_ = declare_parameter("range_stddev_m", 0.10);
    if (!std::isfinite(sigma_) || sigma_ <= 0.0) {
      throw std::invalid_argument("range_stddev_m 必须为有限正数");
    }
    pub_ = create_publisher<Range>("/uwb/ranges", 10);
    const auto ids = declare_parameter<std::vector<std::string>>(
      "vehicle_ids", std::vector<std::string>{"veh1", "veh2", "veh3"});
    for (const auto & id : ids) {
      tracks_[id] = {};
      subs_.push_back(create_subscription<Odom>(
        "/" + id + "/odom", rclcpp::SensorDataQoS(),
        [this, id](Odom::ConstSharedPtr msg) {
          const auto t = rclcpp::Time(msg->header.stamp).nanoseconds();
          const auto & p = msg->pose.pose.position;
          if (t < 0 || !std::isfinite(p.x) || !std::isfinite(p.y)) {return;}
          auto & track = tracks_.at(id);
          if (!track.empty() && t < track.rbegin()->first) {
            for (auto & item : tracks_) {item.second.clear();}
            last_.clear();
          }
          track[t] = {p.x, p.y};
          while (track.begin()->first < t - 2 * period) {track.erase(track.begin());}
          for (const auto & other : tracks_) {
            if (other.first == id || other.second.empty()) {continue;}
            measure(std::min(id, other.first), std::max(id, other.first));
          }
        }));
    }
  }

private:
  // 只在两帧之间插值，任一车缺测超过一个采样周期就跳过该对。
  static bool interpolate(const Track & track, int64_t t, Point & p)
  {
    auto b = track.lower_bound(t);
    if (b == track.end()) {return false;}
    if (b->first == t) {p = b->second; return true;}
    if (b == track.begin()) {return false;}
    const auto a = std::prev(b);
    if (b->first - a->first > period) {return false;}
    const double u = double(t - a->first) / (b->first - a->first);
    p.x = a->second.x + u * (b->second.x - a->second.x);
    p.y = a->second.y + u * (b->second.y - a->second.y);
    return true;
  }

  void measure(const std::string & a, const std::string & b)
  {
    const auto & x = tracks_.at(a);
    const auto & y = tracks_.at(b);
    const auto t = std::min(x.rbegin()->first, y.rbegin()->first) / period * period;
    auto & last = last_[{a, b}];
    Point p, q;
    if (t <= last || !interpolate(x, t, p) || !interpolate(y, t, q)) {return;}
    last = t;
    Range m;
    m.stamp = rclcpp::Time(t);
    m.vehicle_a = a;
    m.vehicle_b = b;
    m.distance_m = std::hypot(p.x - q.x, p.y - q.y) + sigma_ * normal_(rng_);
    m.variance = sigma_ * sigma_;
    m.valid = std::isfinite(m.distance_m) && m.distance_m > 0.0;
    pub_->publish(m);
  }

  double sigma_;
  std::mt19937 rng_{42};
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::map<std::string, Track> tracks_;
  std::map<std::pair<std::string, std::string>, int64_t> last_;
  std::vector<rclcpp::Subscription<Odom>::SharedPtr> subs_;
  rclcpp::Publisher<Range>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UwbRangeSimulator>());
  rclcpp::shutdown();
  return 0;
}
