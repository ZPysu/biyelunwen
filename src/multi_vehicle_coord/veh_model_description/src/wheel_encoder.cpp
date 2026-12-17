#include <array>
#include <cmath>
#include <cstdint>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include "veh_model_description/msg/encoder_counts.hpp"
#include "veh_model_description/encoder_channel.hpp"

namespace veh_model_description
{
namespace cfg = inspection_vehicle::encoder;
using Counts = msg::EncoderCounts;
using encoder_model::Channel;
using encoder_model::period;
using encoder_model::cpr;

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
