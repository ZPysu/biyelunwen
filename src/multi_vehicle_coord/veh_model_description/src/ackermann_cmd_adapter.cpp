#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "veh_model_description/ackermann_math.hpp"

using namespace std::chrono_literals;

namespace veh_model_description
{
class AckermannCmdAdapter : public rclcpp::Node
{
public:
  AckermannCmdAdapter()
  : Node("ackermann_cmd_adapter"), last_command_time_(this->now())
  {
    wheelbase_ = declare_parameter<double>("wheelbase", 0.4);
    max_steer_ = declare_parameter<double>("max_steer", 0.5236);
    max_speed_ = declare_parameter<double>("max_speed", 5.0);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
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
    const bool expired = (now() - last_command_time_).seconds() > command_timeout_;
    const double velocity = expired ? 0.0 : linear_velocity_;
    const double steering = expired ? 0.0 : steering_angle_;
    geometry_msgs::msg::Twist command;
    command.linear.x = velocity;
    command.angular.z = steering_to_yaw_rate(velocity, steering, wheelbase_, max_steer_);
    output_->publish(command);
  }

  double wheelbase_;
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
