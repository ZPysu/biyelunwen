// 独立运动前端。IMU 与后轮编码器共用仿真时基，可切回原关节测速路径。
// 不订阅真值，不修改控制指令，不向现有定位器回灌数据。
#include <algorithm>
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

using Counts = veh_model_description::msg::EncoderCounts;
using CountWindow = veh_model_description::msg::EncoderWindow;

struct Sample
{
  double t, x, z;
  Counts counts{};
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
    const auto source = declare_parameter<std::string>("wheel_source", "joint");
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
    } else if (source == "joint") {
      joint_sub_ = create_subscription<Joint>("joint_states", rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&MotionFrontend::joint, this, std::placeholders::_1));
    } else {
      throw std::invalid_argument("wheel_source 仅支持 encoder 或 joint");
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

  void imu(Imu::SharedPtr msg)
  {
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    if (t < imu_t_ - 0.1) {reset();}
    if (t <= imu_t_) {return;}
    if (t - imu_t_ > 0.05) {
      still_.clear();
      gyros_.clear();
      window_.clear();
    }
    imu_t_ = t;
    double a = msg->linear_acceleration.x;
    const double g = msg->angular_velocity.z;
    if (remove_gravity_) {
      const auto & q = msg->orientation;
      const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
      if (msg->orientation_covariance[0] < 0 || !std::isfinite(norm2) ||
        std::abs(norm2 - 1.0) > 0.05)
      {
        still_.clear();
        return;
      }
      a -= 19.62 * (q.x*q.z - q.w*q.y) / norm2;
    }
    if (!std::isfinite(a) || !std::isfinite(g) ||
      msg->linear_acceleration_covariance[0] < 0 || msg->angular_velocity_covariance[0] < 0)
    {
      still_.clear();
      return;
    }
    if (!ready_) {
      if (!wheels_still_ || joint_t_ < 0 || std::abs(t - joint_t_) > 0.05 ||
        now().seconds() < block_until_ || std::abs(a) > 0.35 || std::abs(g) > 0.03)
      {
        still_.clear();
        return;
      }
      still_.push_back({t, a, g});
      while (still_.size() > static_cast<size_t>(min_count_) &&
        t - still_[1].t >= dwell_ - 1e-7) {still_.pop_front();}
      if (still_.size() < static_cast<size_t>(min_count_) ||
        t - still_.front().t < dwell_ - 1e-7) {return;}
      double ax = 0, wz = 0, xx = 0, zz = 0;
      const double n = still_.size();
      for (const auto & p : still_) {
        ax += p.x; wz += p.z; xx += p.x*p.x; zz += p.z*p.z;
      }
      ax /= n; wz /= n;
      if ((xx - n*ax*ax) > (n-1)*0.04*0.04 ||
        (zz - n*wz*wz) > (n-1)*0.005*0.005) {return;}
      ba_ = ax; bg_ = wz;
      still_.clear();
      status(true);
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
    gyros_.push_back({t,0,g-bg_});
    while (t - gyros_.front().t > 0.5) {gyros_.pop_front();}
    emit();
  }

  // 以累计计数端点作差，不对单帧速度再次积分。短时丢帧仍能保留区间总位移。
  void counts(Counts::ConstSharedPtr msg)
  {
    const double t = rclcpp::Time(msg->stamp).seconds();
    if (!std::isfinite(msg->counts_per_turn) || msg->counts_per_turn < 1) {
      reset();
      return;
    }
    if (joint_t_ >= 0 && (msg->epoch != previous_.epoch ||
      msg->counts_per_turn != previous_.counts_per_turn || t < joint_t_ - 0.1))
    {
      reset();
    }
    if (t <= joint_t_) {return;}
    if (joint_t_ < 0 || t - joint_t_ > 0.0500001) {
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
    window_.push_back({t, 0, 0, *msg});
    if (t - window_.front().t > 0.45) {window_.clear(); return;}
    emit();
  }

  void joint(Joint::SharedPtr msg)
  {
    const double t = rclcpp::Time(msg->header.stamp).seconds();
    if (t < joint_t_ - 0.1) {reset();}
    if (t <= joint_t_) {return;}
    if (t - joint_t_ > 0.05) {still_.clear(); window_.clear();}
    joint_t_ = t;
    auto speed = [&](const std::string & name) -> double {
        const auto i = std::find(msg->name.begin(), msg->name.end(), name);
        const size_t k = i - msg->name.begin();
        return i != msg->name.end() && k < msg->velocity.size() ?
               radius_*msg->velocity[k] : NAN;
      };
    const double l = speed(left_), r = speed(right_);
    if (!std::isfinite(l) || !std::isfinite(r)) {
      wheels_still_ = false;
      still_.clear(); window_.clear();
      return;
    }
    wheels_still_ = std::max(std::abs(l), std::abs(r)) < 0.015;
    if (!wheels_still_) {still_.clear();}
    if (!ready_) {return;}
    window_.push_back({t, (r+l)/2, (r-l)/track_});
    if (t-window_.front().t > 0.45) {window_.clear(); return;}
    emit();
  }

  void emit()
  {
    if (window_.size()<2 || gyros_.size()<2) {return;}
    const double t0 = window_.front().t;
    size_t k=1;
    while (k<window_.size() && window_[k].t-t0 < window_s_-1e-7) {++k;}
    if (k==window_.size() || gyros_.back().t < window_[k].t) {return;}
    const double t1=window_[k].t, dt=t1-t0;
    if (gyros_.front().t > t0 || dt > window_s_ + (encoder_ ? 0.0500001 : 0.03)) {window_.clear(); return;}
    double v=0, yaw=0, gyro=0;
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
      if (b.t-a.t>0.05) {return;}
      gyro+=(hi-lo)*(a.z+(b.z-a.z)*((lo+hi)/2-a.t)/(b.t-a.t));
    }
    v/=dt; yaw/=dt; gyro/=dt;
    Bias raw;
    raw.header.frame_id="base_link";
    raw.header.stamp=rclcpp::Time(static_cast<int64_t>(std::llround((t0+dt/2)*1e9)), RCL_ROS_TIME);
    raw.vector.x=v; raw.vector.y=yaw; raw.vector.z=gyro;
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
    const double scale=simulation_ && !encoder_ ? (1-m)*low_+m*((1-c)*normal_+c*turn_) : 1.0;
    Wheel output;
    output.header=raw.header;
    output.twist.twist.linear.x=scale*v;
    for (size_t i=1;i<6;++i) {output.twist.covariance[7*i]=1e6;}
    output.twist.covariance[0]=sigma_*sigma_;
    wheel_pub_->publish(output);
  }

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
  std::deque<Sample> still_,window_,gyros_;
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
