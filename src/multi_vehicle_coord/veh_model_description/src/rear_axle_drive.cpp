#include <algorithm>
#include "veh_model_description/limits.hpp"
#include "veh_model_description/encoder_channel.hpp"
#include <array>
#include <cmath>
#include <mutex>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>

namespace veh_model_description
{
namespace cfg = inspection_vehicle::physical;
namespace act = inspection_vehicle::actuator;
constexpr int64_t servo_ns = static_cast<int64_t>(act::servo_command_ms * 1000000);
constexpr int64_t motor_ns = static_cast<int64_t>(act::motor_update_ms * 1000000);
constexpr double base = cfg::wheelbase;
constexpr double half_track = cfg::front_track / 2;

// 保留原有插件名与话题。原生插件只发布里程计，本插件控制前轮转向和后轴。
// 每个物理步重新施加力矩，避免把低频 ROS 指令当作单步力矩脉冲。
class RearAxleDrive : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    rear_ = {model->GetJoint("rear_left_joint"), model->GetJoint("rear_right_joint")};
    steer_ = {model->GetJoint("left_steering_joint"), model->GetJoint("right_steering_joint")};
    kp_ = sdf->Get<double>("kp");
    kd_ = sdf->Get<double>("kd");
    acceleration_ = sdf->Get<double>("acceleration");
    torque_ = sdf->Get<double>("torque_limit");
    steer_p_ = sdf->Get<double>("steer_p");
    steer_d_ = sdf->Get<double>("steer_d");
    steer_i_ = sdf->Get<double>("steer_i");
    steer_rate_ = sdf->Get<double>("steer_rate");
    steer_torque_ = sdf->Get<double>("steer_torque");
    if (!rear_[0] || !rear_[1] || !steer_[0] || !steer_[1] ||
      !(kp_ > 0 && kd_ >= 0 && acceleration_ > 0 && torque_ > 0 && torque_ <= 0.35) ||
      !(steer_p_ > 0 && steer_d_ >= 0 && steer_i_ >= 0 && steer_rate_ > 0 &&
      steer_rate_ <= 5.0 && steer_torque_ > 0 && steer_torque_ <= 0.65) ||
      !std::isfinite(kp_ + kd_ + acceleration_ + torque_ + steer_p_ + steer_d_ + steer_i_))
    {
      RCLCPP_ERROR(node_->get_logger(), "底盘关节或控制参数无效，未启动驱动");
      return;
    }
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "ackermann/cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool valid = std::isfinite(msg->linear.x) && std::isfinite(msg->angular.z);
        requested_ = valid ? msg->linear.x : 0.0;
        requested_angle_ = valid ? msg->angular.z : 0.0;
        fresh_ = true;
      });
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {
        update(static_cast<int64_t>(info.simTime.sec) * 1000000000 + info.simTime.nsec);
      });
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fresh_ = false;
    requested_ = requested_angle_ = speed_ = 0.0;
    last_ns_ = received_ns_ = -1;
    servo_target_ = inner_ref_ = 0;
    integral_ = {};
    motors_ = {};
  }

private:
  struct Motor
  {
    encoder_model::Channel encoder;
    int64_t last_count{};
    double trim{}, previous{}, last_ref{}, held{};
    bool have_speed{false};

    // 相邻电机控制时刻按累计计数差测速，不经 ROS 发布队列，也不读理想轮速。
    double measure(double dt)
    {
      const int64_t edges = encoder.total - last_count;
      last_count = encoder.total;
      return static_cast<double>(edges) * encoder_model::turn / (encoder_model::cpr * dt);
    }
  };

  void steer_step(double dt)
  {
    // 单一联动坐标：有符号的内轮参考角。以此限速，外轮也不会超速。
    // 过零换向时两轮同时通过直行点。每个物理步只推进一次共同参考。
    const double tangent = std::tan(servo_target_);
    const double goal = std::atan2(tangent, 1.0 - half_track * std::abs(tangent) / base);
    const double step = steer_rate_ * dt;
    inner_ref_ += std::clamp(goal - inner_ref_, -step, step);
    inner_ref_ = std::clamp(inner_ref_, -cfg::inner_limit, cfg::inner_limit);
    const double inner = std::tan(inner_ref_);
    const double curvature = inner / (base + half_track * std::abs(inner));
    for (size_t i = 0; i < steer_.size(); ++i) {
      const double y = i == 0 ? half_track : -half_track;
      const double ref = std::atan2(base * curvature, 1.0 - y * curvature);
      const double error = ref - steer_[i]->Position(0);
      // 对实测速率做阻尼。积分只补偿近目标处的静摩擦，换向时释放旧补偿。
      const double pd = steer_p_ * error - steer_d_ * steer_[i]->GetVelocity(0);
      if (std::abs(error) > 0.06 || error * integral_[i] < 0.0) {
        integral_[i] = 0.0;
      } else if (std::abs(pd + integral_[i]) < steer_torque_) {
        integral_[i] = std::clamp(integral_[i] + steer_i_ * error * dt, -0.10, 0.10);
      }
      steer_[i]->SetForce(0, std::clamp(pd + integral_[i], -steer_torque_, steer_torque_));
    }
  }

  void motor_step(double target, double dt)
  {
    // 瞬态按两转向节实际角反算后轴中心曲率。此关节状态不提供给定位器。
    const auto tangent = [](double a) {
        return std::tan(std::clamp(a, -cfg::inner_limit, cfg::inner_limit));
      };
    const double left = tangent(steer_[0]->Position(0));
    const double right = tangent(steer_[1]->Position(0));
    const double k = 0.5 * (left / (base + half_track * left) +
      right / (base - half_track * right));
    const double limit = inspection_vehicle::speed_at_curvature(
      k, base, cfg::front_track, cfg::rear_track, cfg::radius);
    const double step = acceleration_ * dt;
    speed_ += std::clamp(std::clamp(target, -limit, limit) - speed_, -step, step);
    // 曲率突变时同时缩放两轮参考，避免独立截断破坏差速比例。
    speed_ = std::clamp(speed_, -limit, limit);
    const double split = cfg::rear_track * k / 2;
    for (size_t i = 0; i < motors_.size(); ++i) {
      auto & motor = motors_[i];
      const double ref = std::clamp(speed_ * (i == 0 ? 1 - split : 1 + split) / cfg::radius,
        -cfg::wheel_rate, cfg::wheel_rate);
      const double actual = motor.measure(dt);
      const double error = ref - actual;
      const double derivative = motor.have_speed ? (actual - motor.previous) / dt : 0;
      motor.previous = actual;
      motor.have_speed = true;

      // 轮端等效有刷直流电机。转速越高，同向驱动余量越小；反向制动仍受硬限矩约束。
      const double stall = act::stall_nm * (i == 0 ? act::left_strength : act::right_strength);
      const double ratio = actual * 60 / (act::speed_intercept_rpm * encoder_model::turn);
      const double upper = std::min(torque_, stall * std::clamp(1 - ratio, 0.0, 1.0));
      const double lower = -std::min(torque_, stall * std::clamp(1 + ratio, 0.0, 1.0));
      const double effort = act::damping_ff * ref + kp_ * error - kd_ * derivative;
      // 停车和换向时清除历史补偿。饱和时只允许积分向解除饱和的方向变化。
      if (std::abs(ref) < 1e-6 || ref * motor.last_ref < 0) {
        motor.trim = 0;
      }
      motor.last_ref = ref;
      if (std::abs(ref) >= 1e-6 &&
        (effort + motor.trim < upper || error < 0) &&
        (effort + motor.trim > lower || error > 0))
      {
        motor.trim = std::clamp(motor.trim + act::motor_ki * error * dt,
          -act::trim_limit_nm, act::trim_limit_nm);
      }
      motor.held = std::clamp(effort + motor.trim, lower, upper);
    }
  }

  void update(int64_t t)
  {
    if (t == last_ns_) {return;}
    // 世界重置或物理步异常跳变后，不追补虚构样本，不沿用旧力矩。
    if (last_ns_ >= 0 && (t < last_ns_ || t - last_ns_ > 50000000)) {Reset();}
    for (size_t i = 0; i < motors_.size(); ++i) {
      const double position = rear_[i]->Position(0);
      if (!std::isfinite(position) || !std::isfinite(steer_[i]->Position(0)) ||
        !std::isfinite(steer_[i]->GetVelocity(0)))
      {
        Reset();
        return;
      }
      auto & channel = motors_[i].encoder;
      if (last_ns_ < 0) {channel.angle = position;} else {channel.advance(position);}
    }
    if (last_ns_ < 0) {
      last_ns_ = motor_stamp_ = next_servo_ = t;
      next_motor_ = t + motor_ns;
      next_sample_ = t + encoder_model::period;
      return;
    }
    const double dt = (t - last_ns_) * 1e-9;
    last_ns_ = t;
    double target, angle;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fresh_) {
        received_ns_ = t;
        fresh_ = false;
      }
      const bool active = received_ns_ >= 0 && t - received_ns_ <= 500000000;
      target = active ? requested_ : 0.0;
      angle = active ? requested_angle_ : 0.0;
    }
    if (t >= next_servo_) {
      next_servo_ += ((t - next_servo_) / servo_ns + 1) * servo_ns;
      const double limit = inspection_vehicle::max_center();
      servo_target_ = std::clamp(angle, -limit, limit);
    }
    steer_step(dt);
    if (t >= next_sample_) {
      next_sample_ += ((t - next_sample_) / encoder_model::period + 1) * encoder_model::period;
      for (auto & motor : motors_) {motor.encoder.sample();}
    }
    if (t >= next_motor_) {
      next_motor_ += ((t - next_motor_) / motor_ns + 1) * motor_ns;
      motor_step(target, (t - motor_stamp_) * 1e-9);
      motor_stamp_ = t;
    }
    // Gazebo 每步清除外力，离散控制输出需要在两个更新时刻之间持续施加。
    for (size_t i = 0; i < motors_.size(); ++i) {
      rear_[i]->SetForce(0, motors_[i].held);
    }
  }

  std::array<gazebo::physics::JointPtr, 2> rear_, steer_;
  std::array<Motor, 2> motors_{};
  std::array<double, 2> integral_{};
  int64_t last_ns_{-1}, received_ns_{-1}, next_servo_{}, next_motor_{}, motor_stamp_{}, next_sample_{};
  double servo_target_{}, inner_ref_{};
  double requested_angle_{}, steer_p_{}, steer_d_{}, steer_i_{}, steer_rate_{}, steer_torque_{};
  double kp_{}, kd_{}, acceleration_{}, torque_{};
  double speed_{}, requested_{};
  bool fresh_{false};
  std::mutex mutex_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  gazebo::event::ConnectionPtr connection_;
};
GZ_REGISTER_MODEL_PLUGIN(RearAxleDrive)
}  // namespace veh_model_description
