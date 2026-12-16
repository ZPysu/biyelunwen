#include <algorithm>
#include <std_msgs/msg/bool.hpp>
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

// ============================================================================
// 文件：pure_pursuit_node.cpp
// 功能：Pure Pursuit 路径跟踪 ROS 2 节点。
//
// 输入：
//   /reference_path —— 参考路径（nav_msgs/Path，任意坐标系，经 TF 变换到 base_frame）
//   /odom           —— 里程计（提供当前速度，并记录实际行驶轨迹）
// 输出：
//   /cmd_vel            —— linear.x 为目标线速度，angular.z 为目标前轮转角
//   /lookahead_point    —— 当前预瞄点（base_frame 下，用于 RViz 调试）
//   /executed_path      —— 实际行驶轨迹（最多保留 5000 个点）
//
// 控制流程（control_step，默认 30Hz）：
//   1) 将参考路径由源坐标系 TF 变换到车辆坐标系 base_frame；
//   2) 找最近点并计算到终点的距离，得到本周期目标速度；
//   3) 按速度计算预瞄距离并插值出预瞄点；
//   4) 由预瞄点计算前轮转角并发布 /cmd_vel。
// 任一环节数据缺失或无效时发布零速指令（安全停车）。
// ============================================================================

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
    // ---------------- 控制器参数（含义见 pure_pursuit_core.hpp） ----------------
    parameters_.wheelbase = declare_parameter<double>("wheelbase", inspection_vehicle::nominal::wheelbase);
    parameters_.max_steer = inspection_vehicle::checked_center(
      declare_parameter<double>("max_steer", inspection_vehicle::max_center()),
      parameters_.wheelbase);
    parameters_.target_speed = declare_parameter<double>("target_speed", 0.5);
    parameters_.lookahead_offset = declare_parameter<double>("lookahead_offset", 0.3);
    parameters_.lookahead_gain = declare_parameter<double>("lookahead_gain", 0.6);
    parameters_.min_lookahead = declare_parameter<double>("min_lookahead", 0.3);
    parameters_.max_lookahead = declare_parameter<double>("max_lookahead", 0.9);
    parameters_.slowdown_distance = declare_parameter<double>("slowdown_distance", 0.6);
    parameters_.goal_tolerance = declare_parameter<double>("goal_tolerance", 0.15);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    if (declare_parameter("wait_for_motion", false)) {
      motion_ready_ = false;
      ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "motion/ready", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {motion_ready_ = m->data;});
    }
    const double frequency = declare_parameter<double>("control_frequency", 30.0);

    // 路径使用 transient_local QoS：先发布后启动控制器也能收到最新路径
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

    // 控制周期由频率参数换算（频率下限保护 1Hz）
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / std::max(frequency, 1.0)));
    timer_ = create_wall_timer(period, std::bind(&PurePursuitNode::control_step, this));
  }

private:
  /// 参考路径回调：缓存路径并重置最近点索引。
  void path_callback(const nav_msgs::msg::Path::SharedPtr message)
  {
    reference_path_ = *message;
    closest_index_ = 0;
    has_path_ = !reference_path_.poses.empty();
  }

  /// 里程计回调：更新当前速度，并记录实际轨迹（滑动窗口上限 5000 点）。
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
    // 控制内存与发布开销：仅保留最近 5000 个轨迹点
    if (executed_path_.poses.size() > 5000) {
      executed_path_.poses.erase(executed_path_.poses.begin());
    }
    executed_path_publisher_->publish(executed_path_);
  }

  /// 发布零速指令（安全停车）。
  void publish_stop()
  {
    command_publisher_->publish(geometry_msgs::msg::Twist());
  }

  /// 将参考路径从源坐标系变换到车辆坐标系 base_frame。
  /// 通过 TF 查询 base_frame <- source_frame 的变换，逐点转换；
  /// 任一点非有限值则整体失败，避免部分无效路径参与控制。
  /// @param transformed 输出：base_frame 下的路径点序列
  /// @return 是否成功
  bool transform_path(std::vector<Point2D> & transformed)
  {
    const std::string source_frame = reference_path_.header.frame_id;
    if (source_frame.empty()) {
      return false;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      // TimePointZero 表示取最新可用变换，超时 50ms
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

  /// 单个控制周期：路径变换 → 终点减速 → 预瞄插值 → 转角计算 → 发布指令。
  void control_step()
  {
    // 数据未就绪：停车
    if (!motion_ready_ || !has_path_ || !has_odom_) {
      publish_stop();
      return;
    }

    std::vector<Point2D> transformed_path;
    if (!transform_path(transformed_path)) {
      publish_stop();
      return;
    }

    // 最近点仅向前搜索；终点在车辆坐标系下的距离决定目标速度
    closest_index_ = nearest_point_index(transformed_path, closest_index_);
    const Point2D & goal = transformed_path.back();
    const double goal_distance = std::hypot(goal.x, goal.y);
    const double linear_speed = approach_speed(goal_distance, parameters_);
    // 已进入终点容差或速度规划为 0：停车
    if (linear_speed <= 0.0) {
      publish_stop();
      return;
    }

    const double lookahead = lookahead_distance(current_speed_, parameters_);
    Point2D target;
    if (!interpolate_lookahead(transformed_path, closest_index_, lookahead, target) ||
      target.x < -0.05)
    {
      // 预瞄点插值失败，或预瞄点在车辆后方（仅允许微小负余量）：停车
      publish_stop();
      return;
    }

    // 计算前轮转角（项目约定 angular.z 直接表示前轮转角）
    const double steering = steering_angle(target.x, target.y, parameters_);
    if (!std::isfinite(linear_speed) || !std::isfinite(steering)) {
      publish_stop();
      return;
    }

    geometry_msgs::msg::Twist command;
    command.linear.x = std::min(linear_speed, inspection_vehicle::command_limit(steering));
    command.angular.z = steering;
    command_publisher_->publish(command);

    // 发布预瞄点供 RViz 调试
    geometry_msgs::msg::PointStamped lookahead_message;
    lookahead_message.header.stamp = now();
    lookahead_message.header.frame_id = base_frame_;
    lookahead_message.point.x = target.x;
    lookahead_message.point.y = target.y;
    lookahead_publisher_->publish(lookahead_message);
  }

  bool motion_ready_{true};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  PursuitParameters parameters_;          ///< 控制器参数
  std::string base_frame_;                ///< 车辆基座坐标系名
  nav_msgs::msg::Path reference_path_;    ///< 最新参考路径（原始坐标系）
  nav_msgs::msg::Path executed_path_;     ///< 实际行驶轨迹（滑动窗口）
  std::size_t closest_index_{0};          ///< 上一周期最近点索引（保证单向搜索）
  double current_speed_{0.0};             ///< 当前线速度（m/s）
  bool has_path_{false};                  ///< 是否收到有效路径
  bool has_odom_{false};                  ///< 是否收到有效里程计

  tf2_ros::Buffer tf_buffer_;             ///< TF 缓存
  tf2_ros::TransformListener tf_listener_;///< TF 监听器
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