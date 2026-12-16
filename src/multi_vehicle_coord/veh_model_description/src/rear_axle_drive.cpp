#include <algorithm>
#include "veh_model_description/limits.hpp"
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
      !(kp_ > 0 && kd_ >= 0 && acceleration_ > 0 && torque_ > 0) ||
      !(steer_p_ > 0 && steer_d_ >= 0 && steer_i_ >= 0 && steer_rate_ > 0 &&
      steer_rate_ <= 5.0 && steer_torque_ > 0 && steer_torque_ <= 0.65) ||
      !std::isfinite(kp_ + kd_ + acceleration_ + torque_ + steer_p_ + steer_d_ + steer_i_))
    {
      RCLCPP_ERROR(node_->get_logger(), "底盘关节或控制参数无效，未启动驱动");
      return;
    }
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/ackermann/cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool valid = std::isfinite(msg->linear.x) && std::isfinite(msg->angular.z);
        requested_ = valid ? msg->linear.x : 0.0;
        requested_angle_ = valid ? msg->angular.z : 0.0;
        fresh_ = true;
      });
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {update(info.simTime.Double());});
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fresh_ = false;
    requested_ = speed_ = 0.0;
    last_ = received_ = -1.0;
    previous_ = {};
    requested_angle_ = 0.0;
    angle_ref_ = {};
    integral_ = {};
  }

private:
  void update(double time)
  {
    if (time < last_) {
      Reset();
    }
    const double dt = last_ < 0 ? 0.0 : time - last_;
    last_ = time;
    if (dt <= 0.0) {
      return;
    }
    double target, angle;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fresh_) {
        received_ = time;
        fresh_ = false;
      }
      const bool active = received_ >= 0.0 && time - received_ <= 0.5;
      target = active ? requested_ : 0.0;
      angle = active ? requested_angle_ : 0.0;
    }

    // 由实际左右轮角反算曲率，转向尚未到位时也按当前几何分配轮速。
    // tan(δL/R) = L κ / (1 ∓ B κ / 2)，后轴中心速度为两轮均值。
    namespace cfg = inspection_vehicle::physical;
    constexpr double base = cfg::wheelbase, half_track = cfg::front_track / 2;
    constexpr double radius = cfg::radius;
    // 内轮先到机械限位。前轮角只取决于转角指令，倒车时由负车速改变横摆方向。
    const double max_angle = inspection_vehicle::max_center();
    const double tangent = std::tan(std::clamp(angle, -max_angle, max_angle));
    for (size_t i = 0; i < steer_.size(); ++i) {
      const double y = i == 0 ? half_track : -half_track;
      const double goal = std::atan2(tangent, 1.0 - y * tangent / base);
      const double step = steer_rate_ * dt;
      angle_ref_[i] += std::clamp(goal - angle_ref_[i], -step, step);
      const double error = angle_ref_[i] - steer_[i]->Position(0);
      // 对实测速率做阻尼。积分只补偿近目标处的静摩擦，换向时释放旧补偿。
      const double pd = steer_p_ * error - steer_d_ * steer_[i]->GetVelocity(0);
      if (std::abs(error) > 0.06 || error * integral_[i] < 0.0) {
        integral_[i] = 0.0;
      } else if (std::abs(pd + integral_[i]) < steer_torque_) {
        integral_[i] = std::clamp(integral_[i] + steer_i_ * error * dt, -0.10, 0.10);
      }
      steer_[i]->SetForce(0, std::clamp(pd + integral_[i], -steer_torque_, steer_torque_));
    }

    const double left = std::tan(steer_[0]->Position(0));
    const double right = std::tan(steer_[1]->Position(0));
    const double k = 0.5 * (left / (base + half_track * left) +
      right / (base - half_track * right));
    // 按实测曲率与前后轮各自的轮距约束中心速度。
    const double limit = inspection_vehicle::speed_at_curvature(
      k, base, cfg::front_track, cfg::rear_track, radius);
    const double step = acceleration_ * dt;
    speed_ += std::clamp(std::clamp(target, -limit, limit) - speed_, -step, step);
    const double split = cfg::rear_track * k / 2;
    for (size_t i = 0; i < rear_.size(); ++i) {
      const double ref = std::clamp(speed_ * (i == 0 ? 1 - split : 1 + split) / radius,
        -cfg::wheel_rate, cfg::wheel_rate);
      const double actual = rear_[i]->GetVelocity(0);
      // 四个轮轴的黏性阻尼均为 0.01 N·m·s/rad，每个驱动轮分担约两个轮轴。
      // 微分作用在测量值上，避免目标变化导致微分冲击。停止时前馈为零。
      const double effort = 0.02 * ref + kp_ * (ref - actual) -
        kd_ * (actual - previous_[i]) / dt;
      previous_[i] = actual;
      rear_[i]->SetForce(0, std::clamp(effort, -torque_, torque_));
    }
  }

  std::array<gazebo::physics::JointPtr, 2> rear_, steer_;
  std::array<double, 2> previous_{};
  std::array<double, 2> angle_ref_{}, integral_{};
  double requested_angle_{}, steer_p_{}, steer_d_{}, steer_i_{}, steer_rate_{}, steer_torque_{};
  double kp_{}, kd_{}, acceleration_{}, torque_{};
  double speed_{}, requested_{}, last_{-1.0}, received_{-1.0};
  bool fresh_{false};
  std::mutex mutex_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  gazebo::event::ConnectionPtr connection_;
};
GZ_REGISTER_MODEL_PLUGIN(RearAxleDrive)
}  // namespace veh_model_description
