#include <array>
#include <cmath>
#include <cstdint>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include "veh_model_description/msg/encoder_counts.hpp"
#include "veh_model_description/profile.hpp"

namespace veh_model_description
{
namespace cfg = inspection_vehicle::encoder;
using Counts = msg::EncoderCounts;
constexpr double turn = 6.283185307179586;
constexpr double cpr = cfg::output_counts > 0 ? cfg::output_counts :
  cfg::motor_lines * cfg::quadrature * cfg::reduction;
constexpr int64_t period = static_cast<int64_t>(cfg::sample_ms * 1000000);
static_assert(period >= 1000000 && period <= 50000000, "encoder sample period: 1..50 ms");
static_assert(cfg::publish_every == static_cast<int>(cfg::publish_every) &&
  cfg::publish_every * period <= 50000000, "encoder publish interval must be <=50 ms");
static_assert(cfg::output_counts > 0 || (cfg::quadrature == 1 || cfg::quadrature == 2 ||
  cfg::quadrature == 4), "invalid AB decode mode");
static_assert(cpr >= 1 && cpr * inspection_vehicle::physical::wheel_rate *
  (period + 1000000) / 1e9 / turn < 32767, "ambiguous 16-bit encoder difference");

// 模拟 AB 相边沿累计。保留不足一计数的相位，反向越过同一边沿会抵消先前计数。
struct Channel
{
  double angle = 0;
  double phase = 0.5;  // 初始位于一个计数区间的中央
  uint16_t timer = 0, sampled = 0;
  int64_t total = 0;

  void advance(double current)
  {
    // 每个物理步解开关节角回绕，兼容连续角和主值角。
    phase += std::remainder(current - angle, turn) * cpr / turn;
    angle = current;
    const auto edges = static_cast<int64_t>(std::floor(phase));
    phase -= edges;
    timer = static_cast<uint16_t>(timer + edges);
  }

  void sample()
  {
    // 窄计数器按模差扩展，负方向跨零不产生正向尖峰。
    const uint16_t d = static_cast<uint16_t>(timer - sampled);
    total += d < 32768 ? static_cast<int>(d) : static_cast<int>(d) - 65536;
    sampled = timer;
  }
};

class WheelEncoder final : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    left_ = model->GetJoint("rear_left_joint");
    right_ = model->GetJoint("rear_right_joint");
    if (!left_ || !right_) {
      RCLCPP_ERROR(node_->get_logger(), "后轮关节缺失，编码器未启用");
      return;
    }
    pub_ = node_->create_publisher<Counts>("motion/encoder_counts", rclcpp::SensorDataQoS());
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {
        update(static_cast<int64_t>(info.simTime.sec) * 1000000000 + info.simTime.nsec);
      });
  }

  void Reset() override
  {
    ++epoch_;
    last_ = -1;
    decimation_ = 0;
    a_ = b_ = Channel{};
  }

private:
  void update(int64_t t)
  {
    const double left = left_->Position(0), right = right_->Position(0);
    if (!std::isfinite(left) || !std::isfinite(right)) {Reset(); return;}
    if (t == last_) {return;}
    if (last_ >= 0 && (t < last_ || t - last_ > 50000000)) {Reset();}
    if (last_ < 0) {
      a_.angle = left;
      b_.angle = right;
      next_ = t + period;
      last_ = t;
      publish(t);
      return;
    }
    last_ = t;
    a_.advance(left);
    b_.advance(right);
    if (t < next_) {return;}
    next_ += ((t - next_) / period + 1) * period;
    a_.sample();
    b_.sample();
    if (++decimation_ >= cfg::publish_every) {
      decimation_ = 0;
      publish(t);
    }
  }

  void publish(int64_t t)
  {
    Counts data;
    data.stamp = rclcpp::Time(t, RCL_ROS_TIME);
    data.epoch = epoch_;
    data.left = a_.total;
    data.right = b_.total;
    data.counts_per_turn = cpr;
    pub_->publish(data);
  }

  Channel a_, b_;
  uint32_t epoch_ = 0;
  int decimation_ = 0;
  int64_t last_ = -1, next_ = 0;
  gazebo_ros::Node::SharedPtr node_;
  gazebo::physics::JointPtr left_, right_;
  rclcpp::Publisher<Counts>::SharedPtr pub_;
  gazebo::event::ConnectionPtr connection_;
};
GZ_REGISTER_MODEL_PLUGIN(WheelEncoder)
}  // namespace veh_model_description
