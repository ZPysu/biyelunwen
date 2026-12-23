#include <std_msgs/msg/bool.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <functional>
#include <iterator>
#include <map>
#include <string>
#include "veh_model_description/msg/independent_state.hpp"
#include "veh_model_description/msg/pf_window_diagnostics.hpp"
#include "veh_model_description/msg/uwb_range.hpp"
#include <memory>
#include <utility>
#include <vector>

#include "veh_model_description/encoder_channel.hpp"
#include "veh_model_description/msg/motion_window.hpp"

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
// 除共享 /map 外，使用车内相对话题；下方列出单车根命名空间下的名称。
//   motion/window   —— 同步路程与惯性测量，按窗口结束时间发布融合位姿
//   /imu            —— 旧模式下触发预测步
//   /cmd_vel        —— 控制指令，提供速度混合与目标转角
//   /gps/local_pose —— GPS 位置观测，触发观测更新 + 条件重采样
//   /scan           —— 激光扫描，触发似然场观测更新（use_lidar=true 时）
//   /camera_sensor/points —— 前视深度点云，匹配已知地图
//   /map            —— 已知占据栅格地图，构建似然场距离场
//   /initialpose    —— 手动初始化粒子分布
// 输出：
//   /pf/pose        —— 带协方差的位姿估计（窗口模式每窗一次，旧模式约30Hz）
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
    use_window_ = declare_parameter("use_motion_window", false);
    vehicle_id_ = declare_parameter<std::string>("vehicle_id", "");
    if (use_window_) {
      diagnostics_pub_ = create_publisher<Diagnostics>("pf/window_diagnostics", 10);
    }
    if (use_window_ && !vehicle_id_.empty()) {
      coop_pub_ = create_publisher<Pose>("pf/cooperative_pose", 10);
      used_pub_ = create_publisher<std_msgs::msg::UInt64>("pf/used_ranges", 10);
      range_sub_ = create_subscription<Range>(
        "/uwb/ranges", rclcpp::SensorDataQoS(), [this](Range::ConstSharedPtr m) {
          if (!m->valid || m->vehicle_a == m->vehicle_b ||
            !std::isfinite(m->distance_m) || m->distance_m <= 0.0 ||
            !std::isfinite(m->variance) || m->variance <= 0.0) {return;}
          const bool own = m->vehicle_a == vehicle_id_ || m->vehicle_b == vehicle_id_;
          auto it = peers_.find(m->vehicle_a == vehicle_id_ ? m->vehicle_b : m->vehicle_a);
          if (it == peers_.end()) {return;}
          // 两辆邻车之间的第三边只用于一致性判断，不参与本车粒子更新。
          if (!own && (peers_.size() != 2 || !peers_.count(m->vehicle_b))) {return;}
          auto & ranges = own ? it->second.ranges : cross_ranges_;
          ranges[rclcpp::Time(m->stamp).nanoseconds()] = m;
          while (ranges.size() > 10) {ranges.erase(ranges.begin());}
        });
      state_pub_ = create_publisher<State>("pf/independent_state", 10);
      for (const auto & id : declare_parameter<std::vector<std::string>>(
          "peer_ids", std::vector<std::string>{}))
      {
        if (id.empty() || id == vehicle_id_) {continue;}
        auto & peer = peers_[id];
        peer.sub = create_subscription<State>(
          "/" + id + "/pf/independent_state", 10, [this, id](State::ConstSharedPtr msg) {
            if (msg->vehicle_id != id || msg->frame_id != "map") {return;}
            auto & states = peers_.at(id).states;
            states[rclcpp::Time(msg->stamp).nanoseconds()] = msg;
            while (states.size() > 3) {states.erase(states.begin());}
          });
      }
    }
    const bool processed = declare_parameter("use_motion_imu", false) || use_window_;
    window_rate_sigma_ = declare_parameter("window_rate_stddev", 0.001685);
    const double confidence = declare_parameter("gps_confidence", 0.95);
    if (!(confidence > 0.0 && confidence < 1.0) ||
      !std::isfinite(window_rate_sigma_) || window_rate_sigma_ < 0.0)
    {
      throw std::invalid_argument("GPS 置信水平或窗口横摆率标准差无效");
    }
    // 二维卡方分布分位数；旧模式默认保留固定方差。
    if (declare_parameter("adaptive_gps", use_window_)) {
      gps_threshold_ = -2.0 * std::log1p(-confidence);
    }
    const double raw_bias = declare_parameter("imu_accel_bias", 0.1);
    if (processed) {
      motion_ready_ = false;
      ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "motion/ready", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          observe_clock();
          motion_ready_ = m->data;
          if (!motion_ready_) {
            reset_motion_state();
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
    use_lidar_ = declare_parameter("use_lidar", true);               // LiDAR 融合开关
    beam_step_ = static_cast<int>(std::max<int64_t>(1, declare_parameter<int>("beam_step", 8)));
    sigma_hit_ = declare_parameter("sigma_hit", 0.20);                // 命中高斯标准差（m）
    z_hit_ = declare_parameter("z_hit", 0.90);                        // 命中权重
    z_rand_ = declare_parameter("z_rand", 0.10);                      // 随机噪声权重
    max_occ_distance_ = declare_parameter("max_occ_distance", 2.0);   // 距离场截断距离（m）
    // 各车使用各自已知起点；单车默认仍从地图原点出发。
    initial_x_ = declare_parameter("initial_x", 0.0);
    initial_y_ = declare_parameter("initial_y", 0.0);
    initial_yaw_ = declare_parameter("initial_yaw", 0.0);
    if (!std::isfinite(initial_x_) || !std::isfinite(initial_y_) || !std::isfinite(initial_yaw_)) {
      throw std::invalid_argument("PF 初始位姿必须为有限值");
    }
    declare_parameter("initial_position_stddev", 0.25);
    declare_parameter("initial_yaw_stddev", 5.0 * M_PI / 180.0);
    declare_parameter("initial_velocity_stddev", 0.10);
    initialize_from_start();

    // ---------------- 发布器 ----------------
    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("pf/pose", 10);
    particles_publisher_ = create_publisher<geometry_msgs::msg::PoseArray>("pf/particles", 5);
    neff_publisher_ = create_publisher<std_msgs::msg::Float64>("pf/neff", 10);
    resample_publisher_ = create_publisher<std_msgs::msg::UInt64>("pf/resample_count", 10);
    // ---------------- 订阅器 ----------------
    if (use_window_) {
      window_sub_ = create_subscription<Window>(
        "motion/window", 10, std::bind(&ParticleFilterNode::on_window, this, std::placeholders::_1));
    } else {
      imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        processed ? "motion/imu" : "imu", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_imu, this, std::placeholders::_1));
      command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, std::bind(&ParticleFilterNode::on_command, this, std::placeholders::_1));
    }
    gps_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "gps/local_pose", 10, std::bind(&ParticleFilterNode::on_gps, this, std::placeholders::_1));
    initial_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10, std::bind(&ParticleFilterNode::on_initial_pose, this, std::placeholders::_1));
    // 地图使用 transient_local QoS：晚启动的本节点也能收到已发布的地图
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&ParticleFilterNode::on_map, this, std::placeholders::_1));
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(), std::bind(&ParticleFilterNode::on_scan, this, std::placeholders::_1));
    camera_x_ = declare_parameter("camera_x", 0.52);
    camera_hfov_ = declare_parameter("camera_hfov", 1.5009831567);
    if (!std::isfinite(camera_x_) || !(camera_hfov_ > 0 && camera_hfov_ < M_PI)) {
      throw std::invalid_argument("深度相机安装位置或视场无效");
    }
    camera_frame_ = (vehicle_id_.empty() ? "" : vehicle_id_ + "/") + std::string("camera_optical_link");
    cloud_subscription_ = create_subscription<Cloud>(
      "camera_sensor/points", rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&ParticleFilterNode::on_cloud, this, std::placeholders::_1));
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
  using State = veh_model_description::msg::IndependentState;
  using Range = veh_model_description::msg::UwbRange;
  struct Peer
  {
    rclcpp::Subscription<State>::SharedPtr sub;
    std::map<int64_t, State::ConstSharedPtr> states;
    std::map<int64_t, Range::ConstSharedPtr> ranges;
  };
  std::string vehicle_id_;
  std::map<std::string, Peer> peers_;
  std::map<int64_t, Range::ConstSharedPtr> cross_ranges_;
  State independent_;  ///< 本窗已发布的本车独立状态
  using Diagnostics = veh_model_description::msg::PfWindowDiagnostics;
  Diagnostics diagnostics_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_pub_;
  enum Sensor : size_t {Gps = 0, Scan = 1, Camera = 2};
  struct Observation {
    Sensor sensor;
    std::function<void(ParticleFilterCore &)> apply;
  };
  static constexpr int confirm_windows = 3;
  bool held_once_{false};
  std::string suspect_;
  int suspect_windows_{0};
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr coop_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr used_pub_;
  rclcpp::Subscription<Range>::SharedPtr range_sub_;

  using Window = veh_model_description::msg::MotionWindow;

  // 行驶后停车才暂停 GPS，启动静止阶段仍允许建立初始位置。
  enum class DriveState {Initial, Moving, Parked};

  void reset_motion_state()
  {
    drive_state_ = DriveState::Initial;
    last_zero_ = false;
    pending_.clear();
    diagnostics_ = Diagnostics{};
    held_once_ = false;
    cross_ranges_.clear();
    suspect_.clear();
    suspect_windows_ = 0;
    for (auto & entry : peers_) {
      entry.second.states.clear();
      entry.second.ranges.clear();
    }
  }

  // 用两轮各自的行程判断，避免左右反向计数被平均成零。
  // 只对当前编码器底盘启用。沿用前端静止判据的加速度与角速度范围。
  bool quiet_encoder_window(const Window & m, double duration)
  {
    if (m.source != "encoder" || !m.has_wheel_yaw ||
      !std::isfinite(m.wheel_yaw_radps))
    {
      drive_state_ = DriveState::Initial;
      last_zero_ = false;
      return false;
    }
    namespace enc = veh_model_description::encoder_model;
    const double tick = enc::turn * inspection_vehicle::nominal::radius / enc::cpr;
    const double travel = duration * (std::abs(m.speed_mps) +
      0.5 * inspection_vehicle::nominal::rear_track * std::abs(m.wheel_yaw_radps));
    const bool zero = travel < 0.5 * tick;
    // 允许零计数后的单脉冲量化波动。连续出现脉冲或明显运动即恢复更新。
    const bool quiet = (zero || (last_zero_ && travel < 1.5 * tick)) &&
      std::abs(m.gyro_radps) <= 0.03 && std::abs(m.accel_mps2) <= 0.35;
    if (!quiet) {
      drive_state_ = DriveState::Moving;
    } else if (zero && last_zero_ && drive_state_ == DriveState::Moving) {
      drive_state_ = DriveState::Parked;
    }
    last_zero_ = zero && quiet;
    return quiet;
  }

  // 只在起点初始化、时钟回退或手动重定位时同步先验，正常运行时分别递推。
  void initialize_cooperative()
  {
    if (coop_pub_) {
      cooperative_ = std::make_unique<ParticleFilterCore>(filter_);
    }
  }

  template<typename Action>
  void for_each_filter(Action action)
  {
    action(filter_);
    if (cooperative_) {action(*cooperative_);}
  }

  void initialize_from_start()
  {
    filter_.initialize(
      initial_x_, initial_y_, initial_yaw_, 0.0,
      get_parameter("initial_position_stddev").as_double(),
      get_parameter("initial_yaw_stddev").as_double(),
      get_parameter("initial_velocity_stddev").as_double());
    initialize_cooperative();
  }

  void observe_clock()
  {
    const auto clock_stamp = now().nanoseconds();
    if (clock_stamp < last_clock_stamp_) {
      initialize_from_start();
      reset_motion_state();
      reset_stamp_ = 0;
      last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_published_stamp_ = -1;
      resample_count_ = 0;
      steering_ = 0;
      last_command_time_ = now();
    }
    last_clock_stamp_ = clock_stamp;
  }

  // 当前节点由单线程执行器驱动。只缓存尚未覆盖的观测，不回滚已完成的窗口。
  void schedule(Sensor sensor, const builtin_interfaces::msg::Time & stamp,
    std::function<void(ParticleFilterCore &)> update)
  {
    if (!motion_ready_) {return;}
    if (!use_window_) {update(filter_); return;}
    observe_clock();
    const auto ns = rclcpp::Time(stamp).nanoseconds();
    if (ns < last_imu_time_.nanoseconds()) {
      ++diagnostics_.late[sensor];
      return;
    }
    pending_.emplace(ns, Observation{sensor, std::move(update)});
    // 前端停发或窗口异常时限制积压，避免无限保留扫描数据。
    while (pending_.size() > 64) {
      ++diagnostics_.overflow[pending_.begin()->second.sensor];
      pending_.erase(pending_.begin());
    }
  }

  void on_window(Window::ConstSharedPtr m)
  {
    if (!motion_ready_) {return;}
    observe_clock();
    const auto start = rclcpp::Time(m->start).nanoseconds();
    const auto end = rclcpp::Time(m->finish).nanoseconds();
    const auto previous = last_imu_time_.nanoseconds();
    if (end <= reset_stamp_ || end <= start || start < previous || !std::isfinite(m->speed_mps) ||
      !std::isfinite(m->speed_variance) || m->speed_variance < 0.0 ||
      !std::isfinite(m->gyro_radps) || !std::isfinite(m->accel_mps2)) {return;}
    const double duration = (end - start) * 1e-9;
    if (previous > 0 && previous != start) {
      suspect_windows_ = 0;
      suspect_.clear();
      held_once_ = false;
      drive_state_ = DriveState::Initial;
      last_zero_ = false;
      RCLCPP_WARN(get_logger(), "运动窗口不连续，跳过缺口，未补推缺失路程");
    }
    const bool quiet = quiet_encoder_window(*m, duration);
    // 保留实际累计脉冲对应的路程，静止时不注入行驶噪声或积分陀螺零漂。
    const double accel = quiet ? 0.0 : m->accel_mps2;
    for_each_filter([&](ParticleFilterCore & pf) {
      pf.begin_window(
        m->speed_mps, quiet ? 0.0 : std::sqrt(m->speed_variance),
        quiet ? 0.0 : m->gyro_radps, quiet ? 0.0 : window_rate_sigma_);
    });
    // 手动重定位可能落在窗内，只传播重定位以后的那一段。
    const auto begin = std::max(start, reset_stamp_);
    bool has_scan = false, has_camera = false;
    for (auto it = pending_.lower_bound(begin); it != pending_.end() && it->first <= end; ++it) {
      has_scan |= it->second.sensor == Scan;
      has_camera |= it->second.sensor == Camera;
    }
    shared_view_ = has_scan && has_camera;
    diagnostics_.wheel_source = m->source;
    diagnostics_.speed_mps = m->speed_mps;
    diagnostics_.gyro_radps = quiet ? 0.0 : m->gyro_radps;
    diagnostics_.accel_mps2 = accel;
    double elapsed = (begin - start) * 1e-9;
    while (!pending_.empty() && pending_.begin()->first <= end) {
      auto event = pending_.begin();
      if (event->first >= begin) {
        const double next = (event->first - start) * 1e-9;
        // 同一条本车观测在各自的预测分布上更新一次。
        for_each_filter([&](ParticleFilterCore & pf) {
          pf.advance_window(elapsed, next, duration, accel);
          event->second.apply(pf);
        });
        elapsed = next;
      } else {
        ++diagnostics_.late[event->second.sensor];
      }
      pending_.erase(event);
    }
    for_each_filter([&](ParticleFilterCore & pf) {
      pf.advance_window(elapsed, duration, duration, accel);
    });
    last_imu_time_ = rclcpp::Time(m->finish, get_clock()->get_clock_type());
    publish_estimate();
    diagnostics_.decision = "independent";
    if (cooperative_) {publish_cooperative(begin, end, duration, accel);}
    diagnostics_.stamp = m->finish;
    diagnostics_pub_->publish(diagnostics_);
    diagnostics_ = Diagnostics{};
  }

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
    observe_clock();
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
    schedule(Gps, message->header.stamp,
      [this, message](ParticleFilterCore & pf) {apply_gps(pf, message);});
  }

  void apply_gps(
    ParticleFilterCore & pf, const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr & message)
  {
    if (use_window_ && drive_state_ == DriveState::Parked) {
      RCLCPP_DEBUG(get_logger(), "停车保持：略过本帧 GPS，不累计至起步后");
      return;
    }
    // 从消息协方差读取观测方差，下限保护 0.0025（σ=0.05m）
    const double nominal = message->pose.covariance[0];
    if (!std::isfinite(nominal) || nominal < 0.0) {return;}
    double variance = std::max(0.0025, nominal);
    if (gps_threshold_ > 0.0) {
      const auto & pos = message->pose.pose.position;
      const double nis = pf.gps_nis(pos.x, pos.y, antenna_offset_, variance);
      if (!std::isfinite(nis) || nis < 0.0) {return;}
      // 用二维卡方分位数作为 Cauchy 半权尺度，超限仅用于诊断。
      // 当前观测独立计算，不向下一帧累乘放大倍数。
      const double scale = 1.0 + nis / gps_threshold_;
      variance *= scale;
      RCLCPP_DEBUG(
        get_logger(), "GPS NIS %.4f 卡方超限 %d 当帧方差倍率 %.4f",
        nis, static_cast<int>(nis > gps_threshold_), scale);
    }
    pf.update_gps(
      message->pose.pose.position.x, message->pose.pose.position.y,
      std::sqrt(variance), antenna_offset_);
    if (&pf == &filter_) {++diagnostics_.used[Gps];}
    resample_if_needed(pf);
  }

  /// /map 回调：用已知栅格地图构建 LiDAR 似然场距离场。
  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr message)
  {
    map_diagonal_ = std::hypot(message->info.width, message->info.height) * message->info.resolution;
    if (!likelihood_field_.set_map(
        message->info.width, message->info.height, message->info.resolution,
        message->info.origin.position.x, message->info.origin.position.y,
        message->data, max_occ_distance_))
    {
      RCLCPP_ERROR(get_logger(), "已知地图无效，LiDAR 似然场未更新");
    }
  }

  using Cloud = sensor_msgs::msg::PointCloud2;
  using Beams = std::vector<std::pair<double, double>>;

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr message)
  {
    if (!motion_ready_ || !use_lidar_ || !likelihood_field_.ready()) {return;}
    Beams beams;
    for (size_t i = 0; i < message->ranges.size(); i += beam_step_) {
      const double r = message->ranges[i];
      if (!std::isfinite(r) || r < message->range_min || r > message->range_max) {continue;}
      beams.emplace_back(r, message->angle_min + i * static_cast<double>(message->angle_increment));
    }
    if (beams.size() < 5) {return;}
    schedule(Scan, message->header.stamp,
      [this, beams = std::move(beams), limit = message->range_max](ParticleFilterCore & pf) {
        apply_map_observation(pf, Scan, beams, limit);
      });
  }

  // 当前 Gazebo 深度插件发布有组织点云。只取光轴附近的一条水平切片，
  // 避免地面和高处点投到二维障碍图。同一帧只缓存抽稀后的车体坐标，不保留整幅点云。
  void on_cloud(Cloud::ConstSharedPtr msg)
  {
    if (!motion_ready_) {return;}
    const auto reject = [this](const char * reason) {
      ++diagnostics_.camera_rejected;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "相机点云未采用：%s", reason);
    };
    if (!likelihood_field_.ready()) {reject("等待地图"); return;}
    if (msg->header.frame_id != camera_frame_) {reject("光学坐标系不匹配"); return;}
    const size_t width = msg->width, height = msg->height, step = msg->point_step;
    if (height < 2 || width < 5 || step < 12 || msg->is_bigendian) {
      reject("需要小端有组织 XYZ 点云"); return;
    }
    // 兼容部分 Gazebo 插件把整帧长度写入 row_step 的情况，只在紧密排列时回退。
    const size_t packed = width * step;
    size_t stride = msg->row_step;
    if (msg->data.size() % height == 0 && msg->data.size() / height == packed) {
      stride = packed;
    }
    if (stride < packed || stride > msg->data.size() / height) {
      reject("行宽与数据长度不符"); return;
    }
    size_t ox = step, oy = step, oz = step;
    for (const auto & field : msg->fields) {
      if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1 ||
        field.offset > step - sizeof(float)) {continue;}
      if (field.name == "x") {ox = field.offset;}
      if (field.name == "y") {oy = field.offset;}
      if (field.name == "z") {oz = field.offset;}
    }
    if (ox == step || oy == step || oz == step) {reject("缺少 XYZ 字段"); return;}
    const auto * row = msg->data.data() + ((height - 1) / 2) * stride;
    Beams beams;
    // 保持与 360 束激光抽稀后近似的角采样密度，至少保留五个候选点。
    const size_t count = std::min(width, std::max<size_t>(
        5, static_cast<size_t>(std::ceil(camera_hfov_ * 180.0 / M_PI / beam_step_))));
    for (size_t i = 0; i < count; ++i) {
      const auto * point = row + ((2 * i + 1) * width / (2 * count)) * step;
      float x, y, z;
      std::memcpy(&x, point + ox, sizeof(x));
      std::memcpy(&y, point + oy, sizeof(y));
      std::memcpy(&z, point + oz, sizeof(z));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z <= 0) {continue;}
      // camera_optical_link 的 z 向前、x 向右。水平安装，后轴中心为本车定位原点。
      const double forward = camera_x_ + z, left = -x;
      const double range = std::hypot(forward, left);
      if (range > map_diagonal_) {continue;}
      beams.emplace_back(range, std::atan2(left, forward));
    }
    if (beams.size() < 5) {reject("有效深度点不足"); return;}
    schedule(Camera, msg->header.stamp, [this, beams = std::move(beams)](ParticleFilterCore & pf) {
      apply_map_observation(pf, Camera, beams, map_diagonal_);
    });
  }

  void apply_map_observation(
    ParticleFilterCore & pf, Sensor sensor, const Beams & beams, double range_max)
  {
    // 两类传感器同窗可用时分摊前方视场的地图信息。后方激光仍保留原权重。
    // 这是对重叠视场的近似，未把相机像素当作大量独立测量。
    const double camera_share = shared_view_ ? 0.5 * camera_hfov_ / (2.0 * M_PI) : 1.0;
    std::vector<double> scores(pf.particles().size(), 0.0);
    for (size_t i = 0; i < pf.particles().size(); ++i) {
      const auto & particle = pf.particles()[i];
      if (likelihood_field_.distance_at(particle.x, particle.y) == 0.0) {
        scores[i] = -50.0;
        continue;
      }
      for (const auto & [range, angle] : beams) {
        const double yaw = particle.yaw + angle;
        const double weight = sensor == Camera ? camera_share :
          (shared_view_ && std::abs(angle) <= camera_hfov_ / 2.0 ? 0.5 : 1.0);
        scores[i] += weight * likelihood_field_.beam_log_likelihood(
          particle.x + range * std::cos(yaw), particle.y + range * std::sin(yaw),
          range_max, sigma_hit_, z_hit_, z_rand_);
      }
      scores[i] /= static_cast<double>(beams.size());
    }
    pf.apply_log_likelihood(scores);
    if (&pf == &filter_) {
      ++diagnostics_.used[sensor];
      if (sensor == Camera) {diagnostics_.camera_points += beams.size();}
    }
    resample_if_needed(pf);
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
    initialize_cooperative();
    reset_motion_state();
    if (use_window_) {reset_stamp_ = now().nanoseconds();}
    // 重置时间锚点与发布状态，避免新旧位姿时间戳冲突
    last_imu_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_published_stamp_ = -1;
    resample_count_ = 0;
  }

  // 两套粒子按各自的有效粒子数重采样。原统计话题只反映独立 PF。
  void resample_if_needed(ParticleFilterCore & pf)
  {
    const double neff_before = pf.effective_sample_size();
    if (neff_before < 0.5 * pf.particles().size()) {
      pf.low_variance_resample();
      if (&pf == &filter_) {++resample_count_;}
    }
    if (&pf == &filter_) {publish_statistics(neff_before);}
  }

  // 独立状态短时匀速对齐；协同后验不参与可信度判断。
  static State aligned(State s, int64_t t)
  {
    const double travel = s.speed_mps * ((t - rclcpp::Time(s.stamp).nanoseconds()) * 1e-9);
    s.x += travel * std::cos(s.yaw);
    s.y += travel * std::sin(s.yaw);
    return s;
  }

  static const State * peer_state(const Peer & peer, int64_t begin, int64_t end, int64_t t)
  {
    auto it = peer.states.upper_bound(end);
    if (it == peer.states.begin()) {return nullptr;}
    --it;
    const auto & s = *it->second;
    if (!s.valid || !valid_state(s) || std::abs(t - it->first) > end - begin) {return nullptr;}
    return &s;
  }

  static double projected_variance(const State & s, double dx, double dy, double d)
  {
    if (d == 0.0) {return s.variance_x + s.variance_y;}
    const double ux = dx / d, uy = dy / d;
    return std::max(0.0, ux * ux * s.variance_x + uy * uy * s.variance_y +
      2.0 * ux * uy * s.covariance_xy);
  }

  // 仅在判别时计入两端位置不确定性。标量距离采用一维卡方 95% 参考尺度。
  static bool inconsistent(const State & a, const State & b, const Range & range)
  {
    const double dx = a.x - b.x, dy = a.y - b.y;
    const double d = std::hypot(dx, dy);
    const double variance = range.variance + projected_variance(a, dx, dy, d) +
      projected_variance(b, dx, dy, d);
    const double error = d - range.distance_m;
    return error * error > 3.84146 * variance;
  }

  void classify_ranges(int64_t begin, int64_t end)
  {
    diagnostics_.decision = "missing";
    if (peers_.size() != 2 || !independent_.valid ||
      rclcpp::Time(independent_.stamp).nanoseconds() != end) {return;}
    const auto & a = *peers_.begin();
    const auto & b = *std::next(peers_.begin());
    // 每窗只判一次，取三边都具备的最新公共测距时刻，不拼接不同时刻的距离。
    auto cross = cross_ranges_.upper_bound(end);
    while (cross != cross_ranges_.begin()) {
      --cross;
      const auto t = cross->first;
      if (t <= begin) {break;}
      const auto ra = a.second.ranges.find(t), rb = b.second.ranges.find(t);
      if (ra == a.second.ranges.end() || rb == b.second.ranges.end()) {continue;}
      const auto sa = peer_state(a.second, begin, end, t);
      const auto sb = peer_state(b.second, begin, end, t);
      if (!sa || !sb) {continue;}
      const auto self = aligned(independent_, t);
      const auto pa = aligned(*sa, t), pb = aligned(*sb, t);
      diagnostics_.decision_ns = t;
      const bool cross_bad = inconsistent(pa, pb, *cross->second);
      const bool bad_a = inconsistent(self, pa, *ra->second);
      const bool bad_b = inconsistent(self, pb, *rb->second);
      if (cross_bad && bad_a != bad_b) {
        diagnostics_.decision = "peer";
        diagnostics_.candidate = bad_a ? a.first : b.first;
      } else if (!cross_bad && bad_a && bad_b) {
        diagnostics_.decision = "self";
      } else if (!cross_bad && !bad_a && !bad_b) {
        diagnostics_.decision = "normal";
      } else {
        diagnostics_.decision = "ambiguous";
      }
      return;
    }
  }

  void update_suspect(int64_t begin, int64_t end)
  {
    classify_ranges(begin, end);
    const bool unknown = diagnostics_.decision == "missing" ||
      diagnostics_.decision == "ambiguous";
    if (!diagnostics_.candidate.empty()) {
      if (suspect_ != diagnostics_.candidate) {suspect_windows_ = 0;}
      suspect_ = diagnostics_.candidate;
      if (suspect_windows_ < confirm_windows) {++suspect_windows_;}
      held_once_ = false;
    } else if (unknown && suspect_windows_ == confirm_windows && !held_once_) {
      // 已确认的降权最多延续一个不确定窗口；未确认时仍严格要求连续三窗。
      held_once_ = true;
    } else {
      held_once_ = false;
      suspect_.clear();
      suspect_windows_ = 0;
    }
    diagnostics_.confirmations = suspect_windows_;
    if (suspect_windows_ == confirm_windows) {diagnostics_.downweighted_peer = suspect_;}
  }

  // 每个邻车只用当前窗内的最新测距，协同后验留在本车，不回写独立 PF。
  void publish_cooperative(int64_t begin, int64_t end, double duration, double accel)
  {
    auto & local = *cooperative_;
    update_suspect(begin, end);
    std_msgs::msg::UInt64 used;
    for (const auto & item : peers_) {
      const auto & peer = item.second;
      auto range = peer.ranges.upper_bound(end);
      if (range == peer.ranges.begin()) {continue;}
      --range;
      const auto t = range->first;
      if (t <= begin) {continue;}
      const auto state = peer_state(peer, begin, end, t);
      if (!state) {continue;}
      const auto s = aligned(*state, t);
      // 仅减弱可疑邻车对本车的约束，保留其 10% 对数似然贡献。
      const double weight = item.first == diagnostics_.downweighted_peer ? 0.1 : 1.0;
      diagnostics_.peers.push_back(item.first);
      diagnostics_.range_ns.push_back(t);
      diagnostics_.state_offset_ns.push_back(rclcpp::Time(state->stamp).nanoseconds() - t);
      diagnostics_.weights.push_back(weight);
      const auto & m = *range->second;
      const double elapsed = duration - (end - t) * 1e-9;
      std::vector<double> log_likelihood;
      log_likelihood.reserve(local.particles().size());
      for (auto p : local.particles()) {
        ParticleFilterCore::move_in_window(p, duration, elapsed, duration, accel);
        const double dx = p.x - s.x, dy = p.y - s.y;
        const double d = std::hypot(dx, dy);
        // 本车位置分布由粒子表示，此处只投影邻车协方差。
        const double variance = m.variance + projected_variance(s, dx, dy, d);
        const double error = m.distance_m - d;
        // 各粒子的观测方差不同，保留高斯归一化项。
        log_likelihood.push_back(-0.5 * weight * (error * error / variance + std::log(variance)));
      }
      local.apply_log_likelihood(log_likelihood);
      ++used.data;
    }
    // 先输出本窗加权估计，再为下一窗按需重采样。无测距时延续本车预测和观测更新。
    coop_pub_->publish(make_pose(local.estimate()));
    if (used.data > 0) {resample_if_needed(local);}
    used_pub_->publish(used);
  }

  /// 窗口模式按窗末发布，旧模式按 IMU 时刻发布，同一状态只发布一次。
  void publish_estimate()
  {
    if (!motion_ready_) {return;}
    const auto stamp = last_imu_time_.nanoseconds();
    if (stamp <= 0 || stamp <= last_published_stamp_) {return;}
    last_published_stamp_ = stamp;
    const auto estimate = filter_.estimate();
    pose_publisher_->publish(make_pose(estimate));
    if (!state_pub_) {return;}
    auto & state = independent_;
    state.stamp = last_imu_time_;
    state.frame_id = "map";
    state.vehicle_id = vehicle_id_;
    state.x = estimate.x;
    state.y = estimate.y;
    state.yaw = estimate.yaw;
    state.speed_mps = estimate.velocity;
    state.variance_x = estimate.covariance_x;
    state.variance_y = estimate.covariance_y;
    state.covariance_xy = estimate.covariance_xy;
    state.variance_yaw = estimate.covariance_yaw;
    state.valid = valid_state(state);
    state_pub_->publish(state);
  }

  static bool valid_state(const State & s)
  {
    return std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.yaw) &&
      std::isfinite(s.speed_mps) && std::isfinite(s.covariance_xy) &&
      std::isfinite(s.variance_yaw) && s.variance_yaw >= 0.0 &&
      std::isfinite(s.variance_x) && s.variance_x >= 0.0 &&
      std::isfinite(s.variance_y) && s.variance_y >= 0.0 &&
      std::abs(s.covariance_xy) <= std::sqrt(s.variance_x * s.variance_y);
  }

  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
  Pose make_pose(const StateEstimate & estimate) const
  {
    Pose output;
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
    output.pose.covariance[1] = output.pose.covariance[6] = estimate.covariance_xy;
    return output;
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

  ParticleFilterCore filter_;  ///< 仅使用本车观测，负责对外共享
  std::unique_ptr<ParticleFilterCore> cooperative_;  ///< 三车模式下保留协同后验
  LikelihoodField likelihood_field_;   ///< 激光似然场
  bool motion_ready_{true};
  bool use_window_{false};
  DriveState drive_state_{DriveState::Initial};
  bool last_zero_{false};
  double window_rate_sigma_{}, gps_threshold_{};
  rclcpp::Subscription<Window>::SharedPtr window_sub_;
  std::multimap<std::int64_t, Observation> pending_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  double initial_x_{}, initial_y_{}, initial_yaw_{};
  double wheelbase_{}, antenna_offset_{}, imu_bias_{0.1};
  double process_accel_stddev_{0.1}, process_steer_stddev_{0.02};
  double command_velocity_gain_{0.2}, steering_{0.0};
  double command_timeout_{0.5}, max_steer_{};
  double sigma_hit_{0.2}, z_hit_{0.9}, z_rand_{0.1}, max_occ_distance_{2.0};
  bool use_lidar_{true};
  bool shared_view_{false};
  double camera_x_{}, camera_hfov_{}, map_diagonal_{};
  std::string camera_frame_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_subscription_;
  int beam_step_{8};
  std::uint64_t resample_count_{0};
  std::int64_t reset_stamp_{0};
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