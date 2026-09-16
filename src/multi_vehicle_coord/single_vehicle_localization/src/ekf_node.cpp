#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "single_vehicle_localization/ekf_core.hpp"

namespace single_vehicle_localization
{
class EkfNode final : public rclcpp::Node
{
  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
public:
  EkfNode() : Node("ekf_node")
  {
    wheelbase_ = declare_parameter("wheelbase", 0.4);
    offset_ = declare_parameter("gps_antenna_offset", 0.15);
    bias_ = declare_parameter("imu_accel_bias", 0.1);
    accel_noise_ = declare_parameter("process_accel_stddev", 0.10);
    steer_noise_ = declare_parameter("process_steer_stddev", 0.02);
    gain_ = declare_parameter("command_velocity_gain", 0.2);
    timeout_ = declare_parameter("command_timeout", 0.5);
    max_steer_ = declare_parameter("max_steer", 0.5236);
    initial_position_ = declare_parameter("initial_position_stddev", 0.25);
    initial_yaw_ = declare_parameter("initial_yaw_stddev", 5.0*M_PI/180.0);
    initial_velocity_ = declare_parameter("initial_velocity_stddev", 0.1);
    filter_.initialize(0, 0, 0, 0, initial_position_, initial_yaw_, initial_velocity_);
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
    command_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) {
        filter_.blend_velocity_observation(m->linear.x, gain_);
        steering_ = std::isfinite(m->angular.z) ?
          std::clamp(m->angular.z, -max_steer_, max_steer_) : 0.0;
        last_command_ = now();
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::SharedPtr m) {on_imu(*m);});
    gps_sub_ = create_subscription<Pose>("/gps/local_pose", 10,
      [this](Pose::SharedPtr m) {
        if (m->header.frame_id != "map" || !std::isfinite(m->pose.covariance[0])) {return;}
        filter_.update_gps(m->pose.pose.position.x, m->pose.pose.position.y,
          std::sqrt(std::max(0.0025, m->pose.covariance[0])), offset_);
      });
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
  void on_imu(const sensor_msgs::msg::Imu & m)
  {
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
    if (last_imu_.nanoseconds() == 0) {last_imu_ = stamp; return;}
    const double dt = (stamp-last_imu_).seconds();
    if (dt <= 0) {return;}
    last_imu_ = stamp;
    // 间隔过大时重建时间锚点；禁止用超长 dt 外推。
    if (dt > 0.20) {return;}
    double steering = (now()-last_command_).seconds() <= timeout_ ? steering_ : 0;
    const auto estimate = filter_.estimate();
    if (std::isfinite(m.angular_velocity.z) && estimate.velocity > 0.05) {
      steering = std::clamp(std::atan(wheelbase_*m.angular_velocity.z/estimate.velocity),
        -max_steer_, max_steer_);
    }
    filter_.predict(dt, m.linear_acceleration.x-bias_, steering, wheelbase_,
      accel_noise_, steer_noise_, max_steer_);
  }
  void publish()
  {
    if (last_imu_.nanoseconds() <= 0 || last_imu_.nanoseconds() <= published_) {return;}
    const auto e = filter_.estimate();
    Pose m;
    m.header.stamp = last_imu_; m.header.frame_id = "map";
    m.pose.pose.position.x = e.x; m.pose.pose.position.y = e.y;
    m.pose.pose.orientation.z = std::sin(e.yaw/2);
    m.pose.pose.orientation.w = std::cos(e.yaw/2);
    const int indices[] = {0, 1, 5};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        m.pose.covariance[indices[i]*6+indices[j]] = filter_.covariance()(i, j);
      }
    }
    publisher_->publish(m); published_ = last_imu_.nanoseconds();
  }
  EkfCore filter_;
  double wheelbase_, offset_, bias_, accel_noise_, steer_noise_, gain_, timeout_, max_steer_;
  double initial_position_, initial_yaw_, initial_velocity_;
  double steering_{0};
  int64_t last_clock_stamp_{0};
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
