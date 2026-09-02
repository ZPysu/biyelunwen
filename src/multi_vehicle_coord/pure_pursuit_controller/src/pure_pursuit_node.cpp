#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pure_pursuit_controller/pure_pursuit_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace pure_pursuit_controller
{
class PurePursuitNode : public rclcpp::Node
{
public:
  PurePursuitNode()
  : Node("pure_pursuit_controller"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    parameters_.wheelbase = declare_parameter<double>("wheelbase", 0.4);
    parameters_.max_steer = declare_parameter<double>("max_steer", 0.5236);
    parameters_.target_speed = declare_parameter<double>("target_speed", 0.5);
    parameters_.lookahead_offset = declare_parameter<double>("lookahead_offset", 0.3);
    parameters_.lookahead_gain = declare_parameter<double>("lookahead_gain", 0.6);
    parameters_.min_lookahead = declare_parameter<double>("min_lookahead", 0.3);
    parameters_.max_lookahead = declare_parameter<double>("max_lookahead", 0.9);
    parameters_.slowdown_distance = declare_parameter<double>("slowdown_distance", 0.6);
    parameters_.goal_tolerance = declare_parameter<double>("goal_tolerance", 0.15);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    const double frequency = declare_parameter<double>("control_frequency", 30.0);

    auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_subscription_ = create_subscription<nav_msgs::msg::Path>(
      "/reference_path", path_qos,
      std::bind(&PurePursuitNode::path_callback, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&PurePursuitNode::odom_callback, this, std::placeholders::_1));

    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    lookahead_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>(
      "/lookahead_point", 10);
    executed_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
      "/executed_path", path_qos);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / std::max(frequency, 1.0)));
    timer_ = create_wall_timer(period, std::bind(&PurePursuitNode::control_step, this));
  }

private:
  void path_callback(const nav_msgs::msg::Path::SharedPtr message)
  {
    reference_path_ = *message;
    closest_index_ = 0;
    has_path_ = !reference_path_.poses.empty();
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    current_speed_ = message->twist.twist.linear.x;
    has_odom_ = std::isfinite(current_speed_);
    if (!has_odom_) {
      return;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header = message->header;
    pose.pose = message->pose.pose;
    executed_path_.header = message->header;
    executed_path_.poses.push_back(pose);
    if (executed_path_.poses.size() > 5000) {
      executed_path_.poses.erase(executed_path_.poses.begin());
    }
    executed_path_publisher_->publish(executed_path_);
  }

  void publish_stop()
  {
    command_publisher_->publish(geometry_msgs::msg::Twist());
  }

  bool transform_path(std::vector<Point2D> & transformed)
  {
    const std::string source_frame = reference_path_.header.frame_id;
    if (source_frame.empty()) {
      return false;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(
        base_frame_, source_frame, tf2::TimePointZero, std::chrono::milliseconds(50));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "路径 TF 不可用: %s", error.what());
      return false;
    }

    transformed.clear();
    transformed.reserve(reference_path_.poses.size());
    for (const auto & path_pose : reference_path_.poses) {
      geometry_msgs::msg::PoseStamped input = path_pose;
      input.header.frame_id = source_frame;
      geometry_msgs::msg::PoseStamped output;
      tf2::doTransform(input, output, transform);
      Point2D point{output.pose.position.x, output.pose.position.y};
      if (!finite_point(point)) {
        return false;
      }
      transformed.push_back(point);
    }
    return !transformed.empty();
  }

  void control_step()
  {
    if (!has_path_ || !has_odom_) {
      publish_stop();
      return;
    }

    std::vector<Point2D> transformed_path;
    if (!transform_path(transformed_path)) {
      publish_stop();
      return;
    }

    closest_index_ = nearest_point_index(transformed_path, closest_index_);
    const Point2D & goal = transformed_path.back();
    const double goal_distance = std::hypot(goal.x, goal.y);
    const double linear_speed = approach_speed(goal_distance, parameters_);
    if (linear_speed <= 0.0) {
      publish_stop();
      return;
    }

    const double lookahead = lookahead_distance(current_speed_, parameters_);
    Point2D target;
    if (!interpolate_lookahead(transformed_path, closest_index_, lookahead, target) ||
      target.x < -0.05)
    {
      publish_stop();
      return;
    }

    const double steering = steering_angle(target.x, target.y, parameters_);
    if (!std::isfinite(linear_speed) || !std::isfinite(steering)) {
      publish_stop();
      return;
    }

    geometry_msgs::msg::Twist command;
    command.linear.x = linear_speed;
    command.angular.z = steering;
    command_publisher_->publish(command);

    geometry_msgs::msg::PointStamped lookahead_message;
    lookahead_message.header.stamp = now();
    lookahead_message.header.frame_id = base_frame_;
    lookahead_message.point.x = target.x;
    lookahead_message.point.y = target.y;
    lookahead_publisher_->publish(lookahead_message);
  }

  PursuitParameters parameters_;
  std::string base_frame_;
  nav_msgs::msg::Path reference_path_;
  nav_msgs::msg::Path executed_path_;
  std::size_t closest_index_{0};
  double current_speed_{0.0};
  bool has_path_{false};
  bool has_odom_{false};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr executed_path_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace pure_pursuit_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pure_pursuit_controller::PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}
