#include <std_msgs/msg/bool.hpp>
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

// ============================================================================
// 文件：particle_filter_node.cpp
// 功能：粒子滤波定位 ROS 2 节点（模块二核心节点）。
//
// 数据流：
//   /imu            —— 100Hz，触发预测步（直接在本回调内完成 predict）
//   /cmd_vel        —— 控制指令，提供速度混合与目标转角
//   /gps/local_pose —— GPS 位置观测，触发观测更新 + 条件重采样
//   /scan           —— 激光扫描，触发似然场观测更新（use_lidar=true 时）
//   /map            —— 已知占据栅格地图，构建似然场距离场
//   /initialpose    —— 手动初始化粒子分布
// 输出：
//   /pf/pose        —— 带协方差的位姿估计（30Hz wall timer）
//   /pf/particles   —— 粒子云可视化（5Hz）
//   /pf/neff        —— 重采样前有效粒子数
//   /pf/resample_count —— 累计重采样次数
//
// 坐标系：状态位于 map 系；GPS 观测已由 gps_to_local 转换到 map 系。
// ============================================================================

namespace single_vehicle_localization
{

class ParticleFilterNode final : public rclcpp::Node
{
public:
  ParticleFilterNode()
  : Node("particle_filter_node"),
    // 粒子数 N 与随机种子从参数读取，固定种子保证实验可复现
    filter_(
      static_cast<std::size_t>(declare_parameter<int>("particle_count", 500)),
      static_cast<std::uint32_t>(declare_parameter<int>("random_seed", 42)))
  {
    // ---------------- 模型与运动学参数 ----------------
    wheelbase_ = declare_parameter("wheelbase", inspection_vehicle::nominal::wheelbase);                 // 轴距 L（m）
    antenna_offset_ = declare_parameter("gps_antenna_offset", inspection_vehicle::nominal::gps_x);  // GPS 天线纵向偏移 d（m）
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
            last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
          }
        });
    }
    imu_bias_ = processed ? 0.0 : raw_bias;             // IMU 加速度固定偏置（m/s^2）
    process_accel_stddev_ = declare_parameter("process_accel_stddev", 0.10);  // 预测加速度噪声 σa
    process_steer_stddev_ = declare_parameter("process_steer_stddev", 0.02);  // 预测转角噪声 σδ
    command_velocity_gain_ = declare_parameter("command_velocity_gain", 0.2); // 速度指令混合增益
    command_timeout_ = declare_parameter("command_timeout", 0.5);     // 指令超时（s），超时后转角归零
    max_steer_ = inspection_vehicle::checked_center(
      declare_parameter("max_steer", inspection_vehicle::max_center()), wheelbase_);              // 等效中心转角上限（rad）
    // ---------------- LiDAR 似然场参数 ----------------
    use_lidar_ = declare_parameter("use_lidar", false);               // LiDAR 融合开关
    beam_step_ = static_cast<int>(std::max<int64_t>(1, declare_parameter<int>("beam_step", 8)));
    sigma_hit_ = declare_parameter("sigma_hit", 0.20);                // 命中高斯标准差（m）
    z_hit_ = declare_parameter("z_hit", 0.90);                        // 命中权重
    z_rand_ = declare_parameter("z_rand", 0.10);                      // 随机噪声权重
    max_occ_distance_ = declare_parameter("max_occ_distance", 2.0);   // 距离场截断距离（m）
    // 初始粒子分布：位置/航向/速度标准差
    filter_.initialize(
      0.0, 0.0, 0.0, 0.0,
      declare_parameter("initial_position_stddev", 0.25),
      declare_parameter("initial_yaw_stddev", 5.0 * M_PI / 180.0),
      declare_parameter("initial_velocity_stddev", 0.10));

    // ---------------- 发布器 ----------------
    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/pf/pose", 10);
    particles_publisher_ = create_publisher<geometry_msgs::msg::PoseArray>("/pf/particles", 5);
    neff_publisher_ = create_publisher<std_msgs::msg::Float64>("/pf/neff", 10);
    resample_publisher_ = create_publisher<std_msgs::msg::UInt64>("/pf/resample_count", 10);
    // ---------------- 订阅器 ----------------
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      processed ? "motion/imu" : "/imu", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_imu, this, std::placeholders::_1));
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&ParticleFilterNode::on_command, this, std::placeholders::_1));
    gps_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/gps/local_pose", 10, std::bind(&ParticleFilterNode::on_gps, this, std::placeholders::_1));
    initial_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10, std::bind(&ParticleFilterNode::on_initial_pose, this, std::placeholders::_1));
    // 地图使用 transient_local QoS：晚启动的本节点也能收到已发布的地图
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&ParticleFilterNode::on_map, this, std::placeholders::_1));
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_scan, this, std::placeholders::_1));
    // ---------------- 定时器 ----------------
    // 位姿与粒子云分频发布：位姿 30Hz（约 33ms），粒子云 5Hz（200ms）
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
  /// /cmd_vel 回调：缓存目标线速度与转角。
  /// 注意：本项目的 /cmd_vel.angular.z 语义是“目标前轮转角”，
  /// 由适配器限制速度与中心转角，插件同样接收转角。
  void on_command(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    if (!motion_ready_) {return;}
    // 速度作为辅助约束以低增益混入粒子速度（非真实轮速观测）
    steering_ = std::isfinite(message->angular.z) ?
      std::clamp(message->angular.z, -max_steer_, max_steer_) : 0.0;
    // 仅限制指令先验，不以执行器限速裁剪实测速度或定位状态。
    if (std::isfinite(message->linear.x) && std::isfinite(message->angular.z)) {
      filter_.blend_velocity_observation(
        std::min(message->linear.x, inspection_vehicle::command_limit(steering_)), command_velocity_gain_);
    }
    last_command_time_ = now();
  }

  /// /imu 回调：驱动粒子滤波预测步（100Hz）。
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    if (!motion_ready_) {return;}
    const auto clock_stamp = now().nanoseconds();
    if (clock_stamp < last_clock_stamp_) {
      filter_.initialize(0, 0, 0, 0,
        get_parameter("initial_position_stddev").as_double(),
        get_parameter("initial_yaw_stddev").as_double(),
        get_parameter("initial_velocity_stddev").as_double());
      last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_published_stamp_ = -1;
      steering_ = 0;
      last_command_time_ = now();
    }
    last_clock_stamp_ = clock_stamp;
    const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
    // 纵向加速度无效则丢弃本帧
    if (!std::isfinite(message->linear_acceleration.x)) {return;}
    // 首帧仅记录时间锚点
    if (last_imu_time_.nanoseconds() == 0) {last_imu_time_ = stamp; return;}
    const double dt = (stamp - last_imu_time_).seconds();
    // 旧帧不能把预测锚点向后拉。长间断仅更新锚点，不跨缺口外推。
    if (dt <= 0.0) {return;}
    last_imu_time_ = stamp;
    if (dt > 0.20) {return;}
    // 指令超时则不再使用缓存的转角，避免执行器失效后仍按旧指令预测
    double steering = (now() - last_command_time_).seconds() <= command_timeout_ ? steering_ : 0.0;
    const auto estimate = filter_.estimate();
    if (std::isfinite(message->angular_velocity.z) && estimate.velocity > 0.05) {
      // 使用 IMU 实测横摆角速度修正目标转角模型，降低执行器动态造成的航向误差。
      // 由 omega = v*tan(delta)/L 反解：delta = atan(L*omega/v)
      steering = std::atan(wheelbase_ * message->angular_velocity.z / estimate.velocity);
      steering = std::clamp(steering, -max_steer_, max_steer_);
    }
    filter_.predict(
      dt, message->linear_acceleration.x - imu_bias_, steering, wheelbase_,
      process_accel_stddev_, process_steer_stddev_, max_steer_);
  }

  /// /gps/local_pose 回调：GPS 观测更新 + 条件重采样。
  void on_gps(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    if (!motion_ready_) {return;}
    // 只接受 map 系观测，坐标必须有限
    if (message->header.frame_id != "map" ||
      !std::isfinite(message->pose.pose.position.x) || !std::isfinite(message->pose.pose.position.y))
    {
      return;
    }
    // 从消息协方差读取观测方差，下限保护 0.0025（σ=0.05m）
    const double variance = std::max(0.0025, message->pose.covariance[0]);
    filter_.update_gps(
      message->pose.pose.position.x, message->pose.pose.position.y,
      std::sqrt(variance), antenna_offset_);
    resample_if_needed();
  }

  /// /map 回调：用已知栅格地图构建 LiDAR 似然场距离场。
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

  /// /scan 回调：激光似然场观测更新。
  /// 步骤：
  ///   1) 按 beam_step 抽稀激光束，过滤无效/超量程读数；
  ///   2) 对每个粒子，将各光束端点变换到世界系并查询距离场；
  ///   3) 累计对数似然并按有效束数归一化；
  ///   4) 通过 apply_log_likelihood 更新权重并条件重采样。
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr message)
  {
    if (!motion_ready_) {return;}
    if (!use_lidar_ || !likelihood_field_.ready()) {return;}
    // 1) 抽稀并过滤激光束（保留有限且量程内的读数）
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
      // 粒子位于障碍格内：施加 -50 惩罚，快速淘汰该假设
      if (likelihood_field_.distance_at(particle.x, particle.y) == 0.0) {
        log_likelihoods[i] = -50.0;
        continue;
      }
      // 2)+3) 逐束计算端点的对数似然并累加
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

  /// /initialpose 回调：按给定位姿和协方差重新初始化粒子分布。
  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    if (message->header.frame_id != "map") {return;}
    const auto & q = message->pose.pose.orientation;
    if (!std::isfinite(message->pose.pose.position.x) || !std::isfinite(q.w)) {return;}
    // 四元数 → 航向角 yaw
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    filter_.initialize(
      message->pose.pose.position.x, message->pose.pose.position.y, yaw, 0.0,
      std::sqrt(std::max(0.0025, message->pose.covariance[0])),
      std::sqrt(std::max(0.0001, message->pose.covariance[35])), 0.10);
    // 重置时间锚点与发布状态，避免新旧位姿时间戳冲突
    last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_published_stamp_ = -1;
    resample_count_ = 0;
  }

  /// 条件重采样：Neff < N/2 时执行低方差重采样，并发布统计量。
  /// Neff 在重采样前计算并发布，反映本次更新后的粒子退化程度。
  void resample_if_needed()
  {
    const double neff_before = filter_.effective_sample_size();
    if (filter_.effective_sample_size() < 0.5 * filter_.particles().size()) {
      filter_.low_variance_resample();
      ++resample_count_;
    }
    publish_statistics(neff_before);
  }

  /// 定时发布位姿估计。
  /// 时间戳取最近一次 IMU 时间，并拒绝重复发布时间戳：
  /// wall timer 的频率可能高于时钟粒度，不能把同一 IMU 状态重复标为新估计。
  void publish_estimate()
  {
    if (!motion_ready_) {return;}
    // 状态对应最近一次 IMU 时间；wall timer 不能把粗粒度 /clock 重复标为新估计。
    const auto stamp = last_imu_time_.nanoseconds();
    if (stamp <= 0 || stamp <= last_published_stamp_) {return;}
    last_published_stamp_ = stamp;
    const auto estimate = filter_.estimate();
    geometry_msgs::msg::PoseWithCovarianceStamped output;
    output.header.stamp = last_imu_time_; output.header.frame_id = "map";
    output.pose.pose.position.x = estimate.x; output.pose.pose.position.y = estimate.y;
    // yaw → 四元数（仅绕 z 轴旋转）
    tf2::Quaternion quaternion; quaternion.setRPY(0.0, 0.0, estimate.yaw);
    output.pose.pose.orientation.x = quaternion.x(); output.pose.pose.orientation.y = quaternion.y();
    output.pose.pose.orientation.z = quaternion.z(); output.pose.pose.orientation.w = quaternion.w();
    // 协方差索引：0→xx，7→yy，35→yaw-yaw（行优先 6x6 矩阵对角）
    output.pose.covariance[0] = estimate.covariance_x;
    output.pose.covariance[7] = estimate.covariance_y;
    output.pose.covariance[35] = estimate.covariance_yaw;
    pose_publisher_->publish(output);
  }

  /// 定时发布粒子云（PoseArray），用于 RViz 可视化粒子分布。
  void publish_particles()
  {
    if (!motion_ready_) {return;}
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

  /// 发布 Neff（重采样前）与累计重采样次数。
  void publish_statistics(double neff_before)
  {
    std_msgs::msg::Float64 neff; neff.data = neff_before; neff_publisher_->publish(neff);
    std_msgs::msg::UInt64 count; count.data = resample_count_; resample_publisher_->publish(count);
  }

  ParticleFilterCore filter_;          ///< 粒子滤波核心
  LikelihoodField likelihood_field_;   ///< 激光似然场
  bool motion_ready_{true};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  double wheelbase_{}, antenna_offset_{}, imu_bias_{0.1};
  double process_accel_stddev_{0.1}, process_steer_stddev_{0.02};
  double command_velocity_gain_{0.2}, steering_{0.0};
  double command_timeout_{0.5}, max_steer_{};
  double sigma_hit_{0.2}, z_hit_{0.9}, z_rand_{0.1}, max_occ_distance_{2.0};
  bool use_lidar_{false};
  int beam_step_{8};
  std::uint64_t resample_count_{0};
  std::int64_t last_clock_stamp_{0};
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