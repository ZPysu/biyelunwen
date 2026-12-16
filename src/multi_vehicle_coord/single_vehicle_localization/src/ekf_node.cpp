#include <std_msgs/msg/bool.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "single_vehicle_localization/ekf_core.hpp"

// ============================================================================
// 文件：ekf_node.cpp
// 功能：EKF 基线定位节点。
//
// 与 particle_filter_node 完全共用输入输出约定：
//   输入：/imu、/cmd_vel、/gps/local_pose、/initialpose
//   输出：/ekf/pose（带协方差位姿）
// 用于论文中 EKF 与 PF 在相同数据下的对照实验。
// 区别仅在于滤波核心为 EkfCore（解析雅可比 + Joseph 形式更新）。
// ============================================================================

namespace single_vehicle_localization
{
class EkfNode final : public rclcpp::Node
{
  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
public:
  EkfNode() : Node("ekf_node")
  {
    // ---------------- 参数 ----------------
    wheelbase_ = declare_parameter("wheelbase", inspection_vehicle::nominal::wheelbase);                 // 轴距 L（m）
    offset_ = declare_parameter("gps_antenna_offset", inspection_vehicle::nominal::gps_x);          // GPS 天线偏移 d（m）
    // 单独启动保留历史原始 IMU 基线。运动前端已扣偏，禁止二次扣除。
    const bool processed = declare_parameter("use_motion_imu", false);
    const double raw_bias = declare_parameter("imu_accel_bias", 0.1);
    if (processed) {
      motion_ready_ = false;
      ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "motion/ready", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          motion_ready_ = m->data;
          if (!motion_ready_) {
            last_imu_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
          }
        });
    }
    bias_ = processed ? 0.0 : raw_bias;                 // IMU 加速度偏置
    accel_noise_ = declare_parameter("process_accel_stddev", 0.10);   // 加速度过程噪声
    steer_noise_ = declare_parameter("process_steer_stddev", 0.02);   // 转角过程噪声
    gain_ = declare_parameter("command_velocity_gain", 0.2);          // 速度指令混合增益
    timeout_ = declare_parameter("command_timeout", 0.5);             // 指令超时（s）
    max_steer_ = inspection_vehicle::checked_center(
      declare_parameter("max_steer", inspection_vehicle::max_center()), wheelbase_);              // 等效中心转角上限（rad）
    initial_position_ = declare_parameter("initial_position_stddev", 0.25);
    initial_yaw_ = declare_parameter("initial_yaw_stddev", 5.0*M_PI/180.0);
    initial_velocity_ = declare_parameter("initial_velocity_stddev", 0.1);
    filter_.initialize(0, 0, 0, 0, initial_position_, initial_yaw_, initial_velocity_);
    // 参数合法性校验：非法时直接抛异常，避免带病运行
    if (!std::isfinite(wheelbase_) || wheelbase_ <= 0 ||
      !std::isfinite(max_steer_) || max_steer_ <= 0 || max_steer_ >= M_PI/2 ||
      !std::isfinite(offset_) || !std::isfinite(bias_) ||
      !std::isfinite(accel_noise_) || accel_noise_ < 0 ||
      !std::isfinite(steer_noise_) || steer_noise_ < 0 ||
      !std::isfinite(gain_) || gain_ < 0 || gain_ > 1 ||
      !std::isfinite(timeout_) || timeout_ < 0 ||
      !std::isfinite(initial_position_) || initial_position_ < 0 ||
      !std::isfinite(initial_yaw_) || initial_yaw_ < 0 ||
      !std::isfinite(initial_velocity_) || initial_velocity_ < 0)
    {
      throw std::invalid_argument("EKF 模型参数无效");
    }
    last_imu_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_command_ = last_imu_;
    publisher_ = create_publisher<Pose>("/ekf/pose", 10);
    // /cmd_vel：缓存目标速度与转角，并记录指令时间用于超时判断
    command_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) {
        if (!motion_ready_) {return;}
        steering_ = std::isfinite(m->angular.z) ?
          std::clamp(m->angular.z, -max_steer_, max_steer_) : 0.0;
        // 仅限制指令先验，不以执行器限速裁剪实测速度或定位状态。
        if (std::isfinite(m->linear.x) && std::isfinite(m->angular.z)) {
          filter_.blend_velocity_observation(
            std::min(m->linear.x, inspection_vehicle::command_limit(steering_)), gain_);
        }
        last_command_ = now();
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(processed ? "motion/imu" : "/imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::SharedPtr m) {on_imu(*m);});
    // /gps/local_pose：GPS 观测更新
    gps_sub_ = create_subscription<Pose>("/gps/local_pose", 10,
      [this](Pose::SharedPtr m) {
        if (!motion_ready_) {return;}
        if (m->header.frame_id != "map" || !std::isfinite(m->pose.covariance[0])) {return;}
        filter_.update_gps(m->pose.pose.position.x, m->pose.pose.position.y,
          std::sqrt(std::max(0.0025, m->pose.covariance[0])), offset_);
      });
    // /initialpose：按给定位姿与协方差重置状态
    initial_sub_ = create_subscription<Pose>("/initialpose", 10,
      [this](Pose::SharedPtr m) {
        const auto & p = m->pose.pose;
        const auto & q = p.orientation;
        if (m->header.frame_id != "map" || !std::isfinite(p.position.x) ||
          !std::isfinite(p.position.y) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
          !std::isfinite(q.z) || !std::isfinite(q.w) ||
          !std::isfinite(m->pose.covariance[0]) || !std::isfinite(m->pose.covariance[35]))
        {return;}
        const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
        filter_.initialize(p.position.x, p.position.y, yaw, 0,
          std::sqrt(std::max(0.0025, m->pose.covariance[0])),
          std::sqrt(std::max(0.0001, m->pose.covariance[35])), 0.1);
        last_imu_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
        published_ = -1;
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(33), [this]() {publish();});
  }

private:
  /// /imu 回调：EKF 预测步。
  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    if (!motion_ready_) {return;}
    if (!std::isfinite(m.linear_acceleration.x)) {return;}
    const auto clock_stamp = now().nanoseconds();
    // 只用节点时钟回退识别新一轮仿真，单条乱序 IMU 不触发状态清空。
    if (clock_stamp < last_clock_stamp_) {
      filter_.initialize(0, 0, 0, 0, initial_position_, initial_yaw_, initial_velocity_);
      last_imu_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      published_ = -1;
      steering_ = 0;
      last_command_ = now();
    }
    last_clock_stamp_ = clock_stamp;
    const rclcpp::Time stamp(m.header.stamp, get_clock()->get_clock_type());
    // 首帧仅记录时间锚点
    if (last_imu_.nanoseconds() == 0) {last_imu_ = stamp; return;}
    const double dt = (stamp-last_imu_).seconds();
    if (dt <= 0) {return;}
    last_imu_ = stamp;
    // 间隔过大时重建时间锚点；禁止用超长 dt 外推。
    if (dt > 0.20) {return;}
    // 指令超时后不使用缓存转角
    double steering = (now()-last_command_).seconds() <= timeout_ ? steering_ : 0;
    const auto estimate = filter_.estimate();
    if (std::isfinite(m.angular_velocity.z) && estimate.velocity > 0.05) {
      // 由实测横摆角速度反算前轮转角：delta = atan(L*omega/v)
      steering = std::clamp(std::atan(wheelbase_*m.angular_velocity.z/estimate.velocity),
        -max_steer_, max_steer_);
    }
    filter_.predict(dt, m.linear_acceleration.x-bias_, steering, wheelbase_,
      accel_noise_, steer_noise_, max_steer_);
  }
  /// 定时发布 EKF 位姿估计与 3x3 位置/航向协方差块。
  void publish()
  {
    if (!motion_ready_) {return;}
    if (last_imu_.nanoseconds() <= 0 || last_imu_.nanoseconds() <= published_) {return;}
    const auto e = filter_.estimate();
    Pose m;
    m.header.stamp = last_imu_; m.header.frame_id = "map";
    m.pose.pose.position.x = e.x; m.pose.pose.position.y = e.y;
    // yaw → 四元数（仅 z/w 分量）
    m.pose.pose.orientation.z = std::sin(e.yaw/2);
    m.pose.pose.orientation.w = std::cos(e.yaw/2);
    // 将 4x4 状态协方差的 [x, y, yaw] 子块写入 6x6 位姿协方差
    const int indices[] = {0, 1, 5};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        m.pose.covariance[indices[i]*6+indices[j]] = filter_.covariance()(i, j);
      }
    }
    publisher_->publish(m); published_ = last_imu_.nanoseconds();
  }
  EkfCore filter_;                                   ///< EKF 核心
  bool motion_ready_{true};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  double wheelbase_, offset_, bias_, accel_noise_, steer_noise_, gain_, timeout_, max_steer_;
  double initial_position_, initial_yaw_, initial_velocity_;
  double steering_{0};                               ///< 最近一次指令转角（rad）
  int64_t last_clock_stamp_{0};                      ///< 上一帧节点时钟（纳秒），检测时钟回退
  rclcpp::Time last_imu_{0}, last_command_{0};
  int64_t published_{-1};
  rclcpp::Publisher<Pose>::SharedPtr publisher_;
  rclcpp::Subscription<Pose>::SharedPtr gps_sub_, initial_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<single_vehicle_localization::EkfNode>());
  rclcpp::shutdown();
  return 0;
}