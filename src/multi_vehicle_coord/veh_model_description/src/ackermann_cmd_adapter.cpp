#include <algorithm>
#include "veh_model_description/limits.hpp"
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace veh_model_description
{
class AckermannCmdAdapter : public rclcpp::Node
{
public:
  AckermannCmdAdapter()
  : Node("ackermann_cmd_adapter"), last_command_time_(this->now())
  {
    namespace cfg = inspection_vehicle::physical;
    // 保留旧 ROS 参数名。仅适配器的 max_steer 表示单轮机械角，track 为前轮距。
    const double wheelbase = declare_parameter<double>("wheelbase", cfg::wheelbase);
    const double track = declare_parameter<double>("track", cfg::front_track);
    max_steer_ = declare_parameter<double>("max_steer", cfg::inner_limit);
    max_speed_ = declare_parameter<double>("max_speed", cfg::speed);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
    if (!(wheelbase > 0 && track > 0 && max_steer_ > 0 && max_steer_ <= cfg::inner_limit &&
      max_speed_ > 0 && max_speed_ <= cfg::speed && command_timeout_ > 0) ||
      !std::isfinite(wheelbase + track + command_timeout_))
    {
      throw std::invalid_argument("底盘几何、速度或超时参数超出模型范围");
    }
    // 内侧车轮最先到达关节限位，换算成后轴中心最小半径再限制等效转角。
    max_steer_ = std::min(inspection_vehicle::max_center(),
      inspection_vehicle::center_limit(wheelbase, track, max_steer_));
    input_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&AckermannCmdAdapter::command_callback, this, std::placeholders::_1));
    output_ = create_publisher<geometry_msgs::msg::Twist>("/ackermann/cmd_vel", 10);
    timer_ = create_wall_timer(33ms, std::bind(&AckermannCmdAdapter::publish_command, this));
  }

private:
  void command_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      linear_velocity_ = 0.0;
      steering_angle_ = 0.0;
    } else {
      linear_velocity_ = std::clamp(msg->linear.x, -max_speed_, max_speed_);
      steering_angle_ = std::clamp(msg->angular.z, -max_steer_, max_steer_);
    }
    last_command_time_ = now();
  }

  void publish_command()
  {
    const double age = (now() - last_command_time_).seconds();
    if (age < 0.0 || age > command_timeout_) {
      linear_velocity_ = steering_angle_ = 0.0;
    }
    const double steering = steering_angle_;
    const double limit = inspection_vehicle::command_limit(steering);
    const double velocity = std::clamp(linear_velocity_, -limit, limit);
    geometry_msgs::msg::Twist command;
    command.linear.x = velocity;
    // 内外话题统一为物理前轮等效转角，倒车时保持转向方向。
    command.angular.z = steering;
    output_->publish(command);
  }

  double max_steer_;
  double max_speed_;
  double command_timeout_;
  double linear_velocity_{0.0};
  double steering_angle_{0.0};
  rclcpp::Time last_command_time_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr input_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr output_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<veh_model_description::AckermannCmdAdapter>());
  rclcpp::shutdown();
  return 0;
}
