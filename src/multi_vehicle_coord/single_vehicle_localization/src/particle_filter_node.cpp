#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include "single_vehicle_localization/likelihood_field.hpp"
#include "single_vehicle_localization/particle_filter_core.hpp"

namespace single_vehicle_localization
{

class ParticleFilterNode final : public rclcpp::Node
{
public:
  ParticleFilterNode()
  : Node("particle_filter_node"),
    filter_(
      static_cast<std::size_t>(declare_parameter<int>("particle_count", 500)),
      static_cast<std::uint32_t>(declare_parameter<int>("random_seed", 42)))
  {
    wheelbase_ = declare_parameter("wheelbase", 0.4);
    antenna_offset_ = declare_parameter("gps_antenna_offset", 0.15);
    imu_bias_ = declare_parameter("imu_accel_bias", 0.1);
    process_accel_stddev_ = declare_parameter("process_accel_stddev", 0.10);
    process_steer_stddev_ = declare_parameter("process_steer_stddev", 0.02);
    command_velocity_gain_ = declare_parameter("command_velocity_gain", 0.2);
    command_timeout_ = declare_parameter("command_timeout", 0.5);
    max_steer_ = declare_parameter("max_steer", 0.5236);
    use_lidar_ = declare_parameter("use_lidar", false);
    beam_step_ = static_cast<int>(std::max<int64_t>(1, declare_parameter<int>("beam_step", 8)));
    sigma_hit_ = declare_parameter("sigma_hit", 0.20);
    z_hit_ = declare_parameter("z_hit", 0.90);
    z_rand_ = declare_parameter("z_rand", 0.10);
    max_occ_distance_ = declare_parameter("max_occ_distance", 2.0);
    filter_.initialize(
      0.0, 0.0, 0.0, 0.0,
      declare_parameter("initial_position_stddev", 0.25),
      declare_parameter("initial_yaw_stddev", 5.0 * M_PI / 180.0),
      declare_parameter("initial_velocity_stddev", 0.10));

    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/pf/pose", 10);
    particles_publisher_ = create_publisher<geometry_msgs::msg::PoseArray>("/pf/particles", 5);
    neff_publisher_ = create_publisher<std_msgs::msg::Float64>("/pf/neff", 10);
    resample_publisher_ = create_publisher<std_msgs::msg::UInt64>("/pf/resample_count", 10);
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_imu, this, std::placeholders::_1));
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&ParticleFilterNode::on_command, this, std::placeholders::_1));
    gps_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/gps/local_pose", 10, std::bind(&ParticleFilterNode::on_gps, this, std::placeholders::_1));
    initial_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10, std::bind(&ParticleFilterNode::on_initial_pose, this, std::placeholders::_1));
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&ParticleFilterNode::on_map, this, std::placeholders::_1));
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_scan, this, std::placeholders::_1));
    publish_timer_ = create_wall_timer(
      std::chrono::milliseconds(33), std::bind(&ParticleFilterNode::publish_estimate, this));
    particle_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&ParticleFilterNode::publish_particles, this));
    // 时间戳成员必须与节点时钟同源，否则 now()/消息时间戳相减会抛 time source 异常。
    const auto node_clock_type = get_clock()->get_clock_type();
    last_imu_time_ = rclcpp::Time(0, 0, node_clock_type);
    last_command_time_ = rclcpp::Time(0, 0, node_clock_type);
  }

private:
  void on_command(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    filter_.blend_velocity_observation(message->linear.x, command_velocity_gain_);
    steering_ = std::isfinite(message->angular.z) ?
      std::clamp(message->angular.z, -max_steer_, max_steer_) : 0.0;
    last_command_time_ = now();
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    const rclcpp::Time stamp(message->header.stamp);
    if (!std::isfinite(message->linear_acceleration.x)) {return;}
    if (last_imu_time_.nanoseconds() == 0) {last_imu_time_ = stamp; return;}
    const double dt = (stamp - last_imu_time_).seconds();
    if (dt <= 0.0 || dt > 0.5) {last_imu_time_ = stamp; return;}
    last_imu_time_ = stamp;
    double steering = (now() - last_command_time_).seconds() <= command_timeout_ ? steering_ : 0.0;
    const auto estimate = filter_.estimate();
    if (std::isfinite(message->angular_velocity.z) && estimate.velocity > 0.05) {
      // 使用 IMU 实测横摆角速度修正目标转角模型，降低执行器动态造成的航向误差。
      steering = std::atan(wheelbase_ * message->angular_velocity.z / estimate.velocity);
      steering = std::clamp(steering, -max_steer_, max_steer_);
    }
    filter_.predict(
      dt, message->linear_acceleration.x - imu_bias_, steering, wheelbase_,
      process_accel_stddev_, process_steer_stddev_, max_steer_);
  }

  void on_gps(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    if (message->header.frame_id != "map" ||
      !std::isfinite(message->pose.pose.position.x) || !std::isfinite(message->pose.pose.position.y))
    {
      return;
    }
    const double variance = std::max(0.0025, message->pose.covariance[0]);
    filter_.update_gps(
      message->pose.pose.position.x, message->pose.pose.position.y,
      std::sqrt(variance), antenna_offset_);
    resample_if_needed();
  }

  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr message)
  {
    if (!likelihood_field_.set_map(
        message->info.width, message->info.height, message->info.resolution,
        message->info.origin.position.x, message->info.origin.position.y,
        message->data, max_occ_distance_))
    {
      RCLCPP_ERROR(get_logger(), "已知地图无效，LiDAR 似然场未更新");
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr message)
  {
    if (!use_lidar_ || !likelihood_field_.ready()) {return;}
    std::vector<std::pair<double, double>> beams;
    for (std::size_t index = 0; index < message->ranges.size(); index += beam_step_) {
      const double range = message->ranges[index];
      if (!std::isfinite(range) || range < message->range_min || range > message->range_max) {continue;}
      beams.emplace_back(range, message->angle_min + static_cast<double>(index) * message->angle_increment);
    }
    if (beams.size() < 5) {return;}
    std::vector<double> log_likelihoods(filter_.particles().size(), 0.0);
    for (std::size_t i = 0; i < filter_.particles().size(); ++i) {
      const auto & particle = filter_.particles()[i];
      if (likelihood_field_.distance_at(particle.x, particle.y) == 0.0) {
        log_likelihoods[i] = -50.0;
        continue;
      }
      for (const auto & [range, angle] : beams) {
        const double world_angle = particle.yaw + angle;
        const double endpoint_x = particle.x + range * std::cos(world_angle);
        const double endpoint_y = particle.y + range * std::sin(world_angle);
        log_likelihoods[i] += likelihood_field_.beam_log_likelihood(
          endpoint_x, endpoint_y, message->range_max, sigma_hit_, z_hit_, z_rand_);
      }
      // 按当前帧有效束数归一化，避免相关多束观测使权重过度集中。
      log_likelihoods[i] /= static_cast<double>(beams.size());
    }
    filter_.apply_log_likelihood(log_likelihoods);
    resample_if_needed();
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    if (message->header.frame_id != "map") {return;}
    const auto & q = message->pose.pose.orientation;
    if (!std::isfinite(message->pose.pose.position.x) || !std::isfinite(q.w)) {return;}
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    filter_.initialize(
      message->pose.pose.position.x, message->pose.pose.position.y, yaw, 0.0,
      std::sqrt(std::max(0.0025, message->pose.covariance[0])),
      std::sqrt(std::max(0.0001, message->pose.covariance[35])), 0.10);
    last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_published_stamp_ = -1;
    resample_count_ = 0;
  }

  void resample_if_needed()
  {
    const double neff_before = filter_.effective_sample_size();
    if (filter_.effective_sample_size() < 0.5 * filter_.particles().size()) {
      filter_.low_variance_resample();
      ++resample_count_;
    }
    publish_statistics(neff_before);
  }

  void publish_estimate()
  {
    // 状态对应最近一次 IMU 时间；wall timer 不能把粗粒度 /clock 重复标为新估计。
    const auto stamp = last_imu_time_.nanoseconds();
    if (stamp <= 0 || stamp <= last_published_stamp_) {return;}
    last_published_stamp_ = stamp;
    const auto estimate = filter_.estimate();
    geometry_msgs::msg::PoseWithCovarianceStamped output;
    output.header.stamp = last_imu_time_; output.header.frame_id = "map";
    output.pose.pose.position.x = estimate.x; output.pose.pose.position.y = estimate.y;
    tf2::Quaternion quaternion; quaternion.setRPY(0.0, 0.0, estimate.yaw);
    output.pose.pose.orientation.x = quaternion.x(); output.pose.pose.orientation.y = quaternion.y();
    output.pose.pose.orientation.z = quaternion.z(); output.pose.pose.orientation.w = quaternion.w();
    output.pose.covariance[0] = estimate.covariance_x;
    output.pose.covariance[7] = estimate.covariance_y;
    output.pose.covariance[35] = estimate.covariance_yaw;
    pose_publisher_->publish(output);
  }

  void publish_particles()
  {
    geometry_msgs::msg::PoseArray output; output.header.stamp = last_imu_time_; output.header.frame_id = "map";
    output.poses.reserve(filter_.particles().size());
    for (const auto & particle : filter_.particles()) {
      geometry_msgs::msg::Pose pose; pose.position.x = particle.x; pose.position.y = particle.y;
      tf2::Quaternion quaternion; quaternion.setRPY(0.0, 0.0, particle.yaw);
      pose.orientation.x = quaternion.x(); pose.orientation.y = quaternion.y();
      pose.orientation.z = quaternion.z(); pose.orientation.w = quaternion.w();
      output.poses.push_back(pose);
    }
    particles_publisher_->publish(output);
  }

  void publish_statistics(double neff_before)
  {
    std_msgs::msg::Float64 neff; neff.data = neff_before; neff_publisher_->publish(neff);
    std_msgs::msg::UInt64 count; count.data = resample_count_; resample_publisher_->publish(count);
  }

  ParticleFilterCore filter_;
  LikelihoodField likelihood_field_;
  double wheelbase_{0.4}, antenna_offset_{0.15}, imu_bias_{0.1};
  double process_accel_stddev_{0.1}, process_steer_stddev_{0.02};
  double command_velocity_gain_{0.2}, steering_{0.0};
  double command_timeout_{0.5}, max_steer_{0.5236};
  double sigma_hit_{0.2}, z_hit_{0.9}, z_rand_{0.1}, max_occ_distance_{2.0};
  bool use_lidar_{false};
  int beam_step_{8};
  std::uint64_t resample_count_{0};
  std::int64_t last_published_stamp_{-1};
  rclcpp::Time last_imu_time_{0}, last_command_time_{0};
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr neff_publisher_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr resample_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr gps_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_, particle_timer_;
};

}  // namespace single_vehicle_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<single_vehicle_localization::ParticleFilterNode>());
  rclcpp::shutdown();
  return 0;
}
