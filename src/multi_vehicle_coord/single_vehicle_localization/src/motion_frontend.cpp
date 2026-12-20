// 独立运动前端。IMU 与后轮编码器共用仿真时基，可切回原关节测速路径。
// 不订阅世界里程计。定位演示使用前端输出，独立节点仍可使用历史原始输入。
#include <algorithm>
#include <chrono>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "veh_model_description/msg/motion_window.hpp"
#include "single_vehicle_localization/imu_measurement.hpp"
#include "veh_model_description/msg/encoder_window.hpp"
#include "veh_model_description/limits.hpp"
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

namespace single_vehicle_localization
{
using Imu = sensor_msgs::msg::Imu;
using Joint = sensor_msgs::msg::JointState;
using Command = geometry_msgs::msg::Twist;
using Wheel = geometry_msgs::msg::TwistWithCovarianceStamped;
using Bias = geometry_msgs::msg::Vector3Stamped;
using Ready = std_msgs::msg::Bool;

using Speed = geometry_msgs::msg::TwistStamped;
using Window = veh_model_description::msg::MotionWindow;
using Counts = veh_model_description::msg::EncoderCounts;
using CountWindow = veh_model_description::msg::EncoderWindow;

struct Sample
{
  double t, x, z;
  Counts counts{};
  int64_t stamp_ns{};
};

class MotionFrontend final : public rclcpp::Node
{
public:
  MotionFrontend() : Node("motion_frontend")
  {
    radius_ = positive("wheel_radius", inspection_vehicle::nominal::radius);
    track_ = positive("rear_track", inspection_vehicle::nominal::rear_track);
    const double margin = positive("gate_margin", inspection_vehicle::measurement::gate_margin);
    // 按标称半径换算关节角速度上限，留出标定误差和瞬态裕量。
    gate_ = std::max(inspection_vehicle::physical::speed,
      radius_ * inspection_vehicle::physical::wheel_rate) + margin;
    range_ = declare_parameter("sensor_range", inspection_vehicle::measurement::sensor_range);
    if (!std::isfinite(range_) || range_ < 0 || !std::isfinite(gate_)) {
      throw std::invalid_argument("轮速量程或门控参数无效");
    }
    dwell_ = positive("stationary_seconds", 1.0);
    min_count_ = declare_parameter<int>("min_samples", 80);
    if (min_count_ < 2) {throw std::invalid_argument("min_samples");}
    remove_gravity_ = declare_parameter("remove_gravity", true);
    simulation_ = declare_parameter("simulation_profile", false);
    gravity_ = positive("gravity_mps2", 9.81);
    const auto source_mode = declare_parameter<std::string>("gravity_source", "level_gyro");
    if (source_mode != "level_gyro" && source_mode != "message") {
      throw std::invalid_argument("gravity_source");
    }
    use_orientation_ = source_mode == "message";
    if (use_orientation_ && simulation_) {
      RCLCPP_WARN(get_logger(), "姿态对照模式：使用 Gazebo 提供的姿态，不能作为实车估计结果");
    }
    // 平地约束仅在明确给出时间常数时启用。实车与姿态对照路径默认不使用。
    level_tau_ = declare_parameter("level_return_tau_s", 0.0);
    if (!std::isfinite(level_tau_) || level_tau_ < 0.0) {
      throw std::invalid_argument("level_return_tau_s 必须是非负有限秒数");
    }
    model_.configure(*this, simulation_);
    measured_pub_ = create_publisher<Imu>("motion/imu_raw", rclcpp::SensorDataQoS());
    low_ = positive("scale_low", 1.0);
    normal_ = positive("scale_normal", 1.0);
    turn_ = positive("scale_turn", 1.0);
    sigma_ = positive("wheel_sigma", 0.031);
    left_ = declare_parameter<std::string>("rear_left", "rear_left_joint");
    right_ = declare_parameter<std::string>("rear_right", "rear_right_joint");
    if (left_ == right_) {throw std::invalid_argument("rear joint names");}
    const auto durable = rclcpp::QoS(1).reliable().transient_local();
    ready_pub_ = create_publisher<Ready>("motion/ready", durable);
    bias_pub_ = create_publisher<Bias>("motion/bias", 10);
    inertial_ = create_publisher<Imu>("motion/imu", 100);
    wheel_pub_ = create_publisher<Wheel>("motion/wheel", 10);
    raw_pub_ = create_publisher<Bias>("motion/wheel_raw", 10);
    imu_sub_ = create_subscription<Imu>("imu", rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&MotionFrontend::imu, this, std::placeholders::_1));
    source_ = declare_parameter<std::string>("wheel_source", "joint");
    const auto & source = source_;
    frame_ = declare_parameter<std::string>("motion_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    if (frame_.empty() || imu_frame_.empty()) {throw std::invalid_argument("传感器坐标系不能为空");}
    max_age_ = positive("max_sample_age_s", 0.25);
    gap_ = positive("max_speed_gap_s", 0.06);
    if (gap_ > 0.25 || max_age_ > 2.0) {throw std::invalid_argument("同步缓冲参数超限");}
    sync_pub_ = create_publisher<Window>("motion/window", 10);
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
      const double t = observe_clock();
      if (ready_ && (t - imu_t_ > max_age_ || t - joint_t_ > max_age_)) {
        RCLCPP_WARN(get_logger(), "IMU 或车速超时，撤销就绪，等待重新静止");
        reset();
      }
    });
    window_s_ = positive("wheel_window_s", 0.20);
    if (window_s_ < 0.05 || window_s_ > 0.35) {
      throw std::invalid_argument("wheel_window_s 应在 0.05 至 0.35 秒之间");
    }
    if (source == "encoder") {
      encoder_ = true;
      trace_ = create_publisher<CountWindow>("motion/encoder_window", 10);
      counts_sub_ = create_subscription<Counts>(
        "motion/encoder_counts", rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&MotionFrontend::counts, this, std::placeholders::_1));
    } else if (source == "speed") {
      speed_sub_ = create_subscription<Speed>(
        "motion/speed_input", rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&MotionFrontend::speed, this, std::placeholders::_1));
    } else if (source == "joint") {
      joint_sub_ = create_subscription<Joint>("joint_states", rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&MotionFrontend::joint, this, std::placeholders::_1));
    } else {
      throw std::invalid_argument("wheel_source 仅支持 encoder、joint 或 speed");
    }
    command_sub_ = create_subscription<Command>("cmd_vel", 10,
      [this](Command::SharedPtr m) {
        // 指令只否决静止，不当作轮速。没有控制器时允许用两轮和 IMU 标定。
        if (!std::isfinite(m->linear.x) || std::abs(m->linear.x) > 0.01) {
          block_until_ = now().seconds() + 0.25;
          still_.clear();
        }
      });
    status(false);
  }

private:
  double positive(const std::string & name, double initial)
  {
    const double v = declare_parameter(name, initial);
    if (!std::isfinite(v) || v <= 0.0) {throw std::invalid_argument(name);}
    return v;
  }

  void status(bool value)
  {
    ready_ = value;
    Ready msg;
    msg.data = value;
    ready_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "IMU 初始化状态 %s", value ? "已就绪" : "等待连续静止");
  }

  void reset()
  {
    still_.clear();
    window_.clear();
    gyros_.clear();
    imu_t_ = joint_t_ = block_until_ = -1;
    wheels_still_ = false;
    status(false);
  }

  // 用节点时钟判定换代。迟到的单条消息不能触发整车重置。
  double observe_clock()
  {
    const double t = now().seconds();
    if (t < clock_t_) {
      reset();
      model_.reset();
      model_time_ = -1;
    }
    clock_t_ = t;
    return t;
  }

  bool accept(double stamp, const double & last)
  {
    const double clock = observe_clock();
    // Gazebo 的 /clock 可能落后一个发布周期，容许短暂超前，禁止混用设备上电时间。
    if (stamp <= 0 || stamp <= last || stamp < clock - max_age_ || stamp > clock + 0.05) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "丢弃重复、乱序或时基异常的测量 stamp=%.6f last=%.6f now=%.6f", stamp, last, clock);
      return false;
    }
    return true;
  }

  void imu(Imu::SharedPtr msg)
  {
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    if (msg->header.frame_id != imu_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "IMU 坐标系与配置不符");
      return;
    }
    if (!accept(t, imu_t_)) {return;}
    const double dt = imu_t_ < 0 ? 0 : t - imu_t_;
    if (dt > 0.050001) {
      still_.clear();
      gyros_.clear();
      window_.clear();
      // 丢帧后无法重建这段俯仰变化，停止输出并等待重新静止。
      if (ready_ && remove_gravity_ && !use_orientation_) {status(false);}
    }
    if (t <= model_time_) {return;}
    imu_t_ = t;
    if (!ImuMeasurement::read(msg->linear_acceleration).allFinite() ||
      !ImuMeasurement::read(msg->angular_velocity).allFinite() ||
      msg->linear_acceleration_covariance[0] < 0 || msg->angular_velocity_covariance[0] < 0)
    {
      still_.clear();
      if (ready_) {status(false); window_.clear(); gyros_.clear();}
      return;
    }
    const auto q = msg->orientation;
    const bool has_orientation = msg->orientation_covariance[0] >= 0;
    model_.apply(*msg, model_time_ < 0 ? 0 : t - model_time_);
    model_time_ = t;
    measured_pub_->publish(*msg);
    const Vec acc = ImuMeasurement::read(msg->linear_acceleration);
    const Vec rate = ImuMeasurement::read(msg->angular_velocity);
    double a = acc.x();
    const double g = rate.z();
    if (remove_gravity_ && use_orientation_) {
      const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
      if (!has_orientation || !std::isfinite(norm2) || std::abs(norm2 - 1.0) > 0.05) {
        still_.clear();
        return;
      }
      a -= 2 * gravity_ * (q.x*q.z - q.w*q.y) / norm2;
    }
    if (!ready_) {
      // 已知水平地面时才能把静止纵向比力均值视为偏置。单姿态不能分辨坡度与偏置。
      if (!wheels_still_ || joint_t_ < 0 || std::abs(t - joint_t_) > gap_ + 1e-6 ||
        now().seconds() < block_until_ || std::abs(a) > 0.35 ||
        rate.cwiseAbs().maxCoeff() > 0.03 ||
        (remove_gravity_ && (std::abs(acc.norm() - gravity_) > 0.4 ||
        (!use_orientation_ && (std::abs(acc.y()) > 0.35 || acc.z() < 0)))))
      {
        still_.clear();
        return;
      }
      still_.push_back({t, a, rate});
      while (still_.size() > static_cast<size_t>(min_count_) &&
        t - still_[1].t >= dwell_ - 1e-7) {still_.pop_front();}
      if (still_.size() < static_cast<size_t>(min_count_) ||
        t - still_.front().t < dwell_ - 1e-7) {return;}
      double ax = 0, xx = 0;
      Vec sum = Vec::Zero(), squares = Vec::Zero();
      const double n = still_.size();
      for (const auto & p : still_) {
        ax += p.x; xx += p.x*p.x;
        sum += p.rate;
        squares += p.rate.cwiseProduct(p.rate);
      }
      ax /= n;
      if ((xx - n*ax*ax) > (n-1)*0.04*0.04 ||
        (squares - sum.cwiseProduct(sum)/n).maxCoeff() > (n-1)*0.005*0.005) {return;}
      gyro_zero_ = sum/n;
      up_ = Vec::UnitZ();
      ba_ = ax; bg_ = gyro_zero_.z();
      still_.clear();
      status(true);
    } else if (remove_gravity_ && !use_orientation_) {
      // 在机体系传播向上单位向量，不需要航向或世界真值，行进时不把加速度当作倾角。
      const Vec omega = rate - gyro_zero_;
      const double norm = omega.norm();
      if (norm > 1e-12) {
        up_ = (Eigen::AngleAxisd(-norm * dt, omega / norm) * up_).normalized();
      }
      // 已知水平路面、刚性底盘时，短时倾斜沿用陀螺增量，缓慢衰减累积的倾角误差。
      // 用测量时间而非回调到达时间。对两个水平分量同时约束，避免转弯把
      // 累积的横滚误差投影到纵向。禁止把驱动加速度、转弯向心加速度当作重力。
      if (level_tau_ > 0.0) {
        const double keep = std::exp(-dt / level_tau_);
        const Vec corrected_up = keep * up_ + (1.0 - keep) * Vec::UnitZ();
        if (corrected_up.squaredNorm() > 1e-12) {up_ = corrected_up.normalized();}
      }
      a -= gravity_ * up_.x();
    }
    Bias bias;
    bias.header = msg->header;
    bias.vector.x = ba_;
    bias.vector.z = bg_;
    bias_pub_->publish(bias);
    // 这是仅含纵向加速度和横摆率的平面 IMU，未估计其余轴。
    Imu out;
    out.header = msg->header;
    out.orientation_covariance[0] = -1;
    out.angular_velocity.z = g - bg_;
    out.linear_acceleration.x = a - ba_;
    out.angular_velocity_covariance[0] = out.angular_velocity_covariance[4] = 1e6;
    out.linear_acceleration_covariance[4] = out.linear_acceleration_covariance[8] = 1e6;
    out.linear_acceleration_covariance[0] = msg->linear_acceleration_covariance[0] > 0 ?
      msg->linear_acceleration_covariance[0] : 0.02*0.02;
    out.angular_velocity_covariance[8] = msg->angular_velocity_covariance[8] > 0 ?
      msg->angular_velocity_covariance[8] : 0.001*0.001;
    inertial_->publish(out);
    gyros_.push_back({t,a-ba_,g-bg_});
    while (t - gyros_.front().t > window_s_ + gap_ + max_age_ + 0.1) {gyros_.pop_front();}
    emit();
  }

  // 以累计计数端点作差，不对单帧速度再次积分。短时丢帧仍能保留区间总位移。
  void counts(Counts::ConstSharedPtr msg)
  {
    const double t = rclcpp::Time(msg->stamp).seconds();
    if (!accept(t, joint_t_)) {return;}
    if (!std::isfinite(msg->counts_per_turn) || msg->counts_per_turn < 1) {
      reset();
      return;
    }
    if (joint_t_ >= 0 && (msg->epoch != previous_.epoch ||
      msg->counts_per_turn != previous_.counts_per_turn))
    {
      reset();
    }
    if (joint_t_ < 0 || t - joint_t_ > gap_ + 1e-6) {
      window_.clear();
      still_.clear();
      wheels_still_ = false;
    } else {
      // 一次零增量不构成静止标定。任一轮跳变都打断连续静止窗口，
      // IMU 回调还要求满足时间、样本数、指令和惯性稳定性条件。
      wheels_still_ = previous_.left == msg->left && previous_.right == msg->right;
      if (!wheels_still_) {still_.clear();}
    }
    previous_ = *msg;
    joint_t_ = t;
    if (!ready_) {return;}
    window_.push_back({t, 0, 0, *msg, rclcpp::Time(msg->stamp).nanoseconds()});
    if (t - window_.front().t > window_s_ + gap_ + max_age_) {window_.clear(); return;}
    emit();
  }

  void joint(Joint::SharedPtr msg)
  {
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    if (!accept(t, joint_t_)) {return;}
    auto speed = [&](const std::string & name) -> double {
        const auto i = std::find(msg->name.begin(), msg->name.end(), name);
        const size_t k = i - msg->name.begin();
        return i != msg->name.end() && k < msg->velocity.size() ?
               radius_*msg->velocity[k] : NAN;
      };
    const double l = speed(left_), r = speed(right_);
    velocity_sample(msg->header.stamp, t, l, r);
  }

  void speed(Speed::ConstSharedPtr msg)
  {
    // 实车桥接层提供已对齐到后轴中心的纵向速度，禁止填入指令或融合里程计。
    if (msg->header.frame_id != frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "车速输入坐标系与配置不符");
      return;
    }
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    if (!accept(t, joint_t_)) {return;}
    velocity_sample(msg->header.stamp, t, msg->twist.linear.x, msg->twist.linear.x);
  }

  void velocity_sample(const builtin_interfaces::msg::Time & stamp, double t, double l, double r)
  {
    if (t - joint_t_ > gap_ + 1e-6) {still_.clear(); window_.clear();}
    if (!std::isfinite(l) || !std::isfinite(r)) {
      wheels_still_ = false;
      still_.clear(); window_.clear();
      return;
    }
    joint_t_ = t;
    wheels_still_ = std::max(std::abs(l), std::abs(r)) < 0.015;
    if (!wheels_still_) {still_.clear();}
    if (!ready_) {return;}
    window_.push_back({t, (r+l)/2, (r-l)/track_, Counts{}, rclcpp::Time(stamp).nanoseconds()});
    if (t-window_.front().t > window_s_ + gap_ + max_age_) {window_.clear(); return;}
    emit();
  }

  void emit()
  {
    if (gyros_.size() < 2) {return;}
    // 不外推缺失的左边界。等待 IMU 覆盖右边界后才计算同窗均值。
    while (!window_.empty() && window_.front().t < gyros_.front().t) {window_.pop_front();}
    if (window_.size() < 2) {return;}
    const double t0 = window_.front().t;
    size_t k=1;
    while (k<window_.size() && window_[k].t-t0 < window_s_-1e-6) {++k;}
    if (k==window_.size() || gyros_.back().t < window_[k].t) {return;}
    const int64_t start_ns = window_.front().stamp_ns, end_ns = window_[k].stamp_ns;
    const double t1=window_[k].t, dt=(end_ns-start_ns)*1e-9;
    if (dt > window_s_ + gap_ + 1e-6 || now().seconds() - t1 > max_age_) {
      window_.erase(window_.begin(), window_.begin()+k);
      return;
    }
    double v=0, yaw=0, gyro=0, accel=0;
    CountWindow trace;
    if (encoder_) {
      trace.start = window_.front().counts;
      trace.finish = window_[k].counts;
      const double metres = 6.283185307179586 * radius_ / trace.start.counts_per_turn;
      const double left = metres *
        (static_cast<long double>(trace.finish.left) - trace.start.left);
      const double right = metres *
        (static_cast<long double>(trace.finish.right) - trace.start.right);
      trace.left_mps = left / dt;
      trace.right_mps = right / dt;
      v = (right + left) / 2;
      yaw = (right - left) / track_;
    } else {
      for (size_t i=1;i<=k;++i) {
        auto & a=window_[i-1]; auto & b=window_[i];
        v+=(a.x+b.x)*0.5*(b.t-a.t);
        yaw+=(a.z+b.z)*0.5*(b.t-a.t);
      }
    }
    window_.erase(window_.begin(),window_.begin()+k);
    for (size_t i=1;i<gyros_.size();++i) {
      auto & a=gyros_[i-1]; auto & b=gyros_[i];
      const double lo=std::max(t0,a.t), hi=std::min(t1,b.t);
      if (hi<=lo) {continue;}
      if (b.t-a.t > 0.050001) {return;}
      const double alpha = ((lo-a.t)+(hi-a.t)) / (2*(b.t-a.t));
      gyro += (hi-lo)*(a.z+(b.z-a.z)*alpha);
      accel += (hi-lo)*(a.x+(b.x-a.x)*alpha);
    }
    v/=dt; yaw/=dt; gyro/=dt;
    Bias raw;
    raw.header.frame_id=frame_;
    raw.header.stamp=rclcpp::Time(start_ns + (end_ns-start_ns)/2, RCL_ROS_TIME);
    raw.vector.x=v; raw.vector.y=source_ == "speed" ? NAN : yaw; raw.vector.z=gyro;
    raw_pub_->publish(raw);
    if (encoder_) {trace_->publish(trace);}
    // 前进模型。异常窗口只发布原始诊断，不伪造零速。
    if (v < -0.015 || (range_ > 0 && std::abs(v) > range_) ||
      (simulation_ && v > gate_))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "后轴窗口速度 %.4f m/s 超出前进范围，仅保留 wheel_raw", v);
      return;
    }
    const double m=std::clamp((v-0.30)/0.10,0.0,1.0);
    const double c=std::clamp((std::abs(gyro)-0.15)/0.10,0.0,1.0);
    const double scale=simulation_ && source_ == "joint" ? (1-m)*low_+m*((1-c)*normal_+c*turn_) : 1.0;
    Wheel output;
    output.header=raw.header;
    output.twist.twist.linear.x=scale*v;
    for (size_t i=1;i<6;++i) {output.twist.covariance[7*i]=1e6;}
    output.twist.covariance[0]=sigma_*sigma_;
    Window data;
    data.start = rclcpp::Time(start_ns, RCL_ROS_TIME);
    data.finish = rclcpp::Time(end_ns, RCL_ROS_TIME);
    data.stamp = raw.header.stamp;
    data.duration_s = dt;
    data.frame_id = frame_;
    data.source = source_;
    data.speed_mps = output.twist.twist.linear.x;
    data.speed_variance = output.twist.covariance[0];
    data.accel_mps2 = accel/dt;
    data.gyro_radps = gyro;
    data.has_wheel_yaw = source_ != "speed";
    data.wheel_yaw_radps = raw.vector.y;
    data.published = now();
    sync_pub_->publish(data);
    wheel_pub_->publish(output);
  }

  std::string source_, frame_, imu_frame_;
  double max_age_{}, gap_{}, clock_t_{-1};
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Subscription<Speed>::SharedPtr speed_sub_;
  rclcpp::Publisher<Window>::SharedPtr sync_pub_;
  bool encoder_{false};
  double window_s_{0.20};
  Counts previous_;
  rclcpp::Subscription<Counts>::SharedPtr counts_sub_;
  rclcpp::Publisher<CountWindow>::SharedPtr trace_;
  double gate_, range_;
  double radius_,track_,dwell_,low_,normal_,turn_,sigma_;
  int min_count_;
  bool simulation_,remove_gravity_,ready_{false},wheels_still_{false};
  std::string left_,right_;
  double imu_t_{-1},joint_t_{-1},block_until_{-1},ba_{0},bg_{0};
  using Vec = ImuMeasurement::Vec;
  struct RestSample {double t, x; Vec rate;};
  std::deque<RestSample> still_;
  std::deque<Sample> window_, gyros_;
  ImuMeasurement model_;
  double model_time_{-1}, gravity_{9.81}, level_tau_{0.0};
  bool use_orientation_{false};
  Vec gyro_zero_{Vec::Zero()}, up_{Vec::UnitZ()};
  rclcpp::Publisher<Imu>::SharedPtr measured_pub_;
  rclcpp::Publisher<Ready>::SharedPtr ready_pub_;
  rclcpp::Publisher<Bias>::SharedPtr bias_pub_,raw_pub_;
  rclcpp::Publisher<Imu>::SharedPtr inertial_;
  rclcpp::Publisher<Wheel>::SharedPtr wheel_pub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Joint>::SharedPtr joint_sub_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
};
}  // namespace single_vehicle_localization

int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<single_vehicle_localization::MotionFrontend>());
  rclcpp::shutdown();
  return 0;
}
