#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace single_vehicle_localization
{
// 输入为已含白噪声、上电偏置的比力和角速度。只增加实测支持的残余误差，
// 不把 Gazebo 的姿态当作芯片输出。坐标约定为 x 前、y 左、z 上。
class ImuMeasurement
{
public:
  using Vec = Eigen::Vector3d;
  using Mat = Eigen::Matrix3d;
  using Msg = sensor_msgs::msg::Imu;

  void configure(rclcpp::Node & node, bool simulation)
  {
    const auto seed = node.declare_parameter<int64_t>("imu_seed", 42);
    if (seed < 0 || seed > UINT32_MAX) {throw std::invalid_argument("imu_seed");}
    seed_ = static_cast<uint32_t>(seed);
    const Vec mount = triple(node, "imu_mount_error_rad");
    // 安装残差为敏感轴相对名义轴的 ZYX 欧拉角，测量分量采用逆旋转。
    const Mat rotation = (Eigen::AngleAxisd(mount.z(), Vec::UnitZ()) *
      Eigen::AngleAxisd(mount.y(), Vec::UnitY()) *
      Eigen::AngleAxisd(mount.x(), Vec::UnitX())).inverse().toRotationMatrix();
    for (int i = 0; i < 2; ++i) {
      const std::string prefix = i == 0 ? "accel" : "gyro";
      auto & axis = axes_[i];
      axis.walk = triple(node, prefix + "_bias_rw");
      axis.tau = node.declare_parameter<double>(prefix + "_bias_tau_s", 0.0);
      const Vec scale = triple(node, prefix + "_scale_error");
      if (axis.walk.minCoeff() < 0 || !std::isfinite(axis.tau) || axis.tau < 0 ||
        scale.minCoeff() <= -1) {throw std::invalid_argument(prefix + " IMU 误差参数无效");}
      if (!simulation && (!axis.walk.isZero(0) || !scale.isZero(0) || !mount.isZero(0))) {
        throw std::invalid_argument("实车模式不能注入仿真 IMU 误差");
      }
      axis.transform = (Vec::Ones() + scale).asDiagonal() * rotation;
    }
    reset();
  }

  void reset()
  {
    for (int i = 0; i < 2; ++i) {
      axes_[i].bias.setZero();
      for (int j = 0; j < 3; ++j) {
        axes_[i].rng[j].seed(seed_ + 3 * i + j);
      }
    }
  }

  void apply(Msg & msg, double dt)
  {
    axes_[0].apply(msg.linear_acceleration, msg.linear_acceleration_covariance, dt);
    axes_[1].apply(msg.angular_velocity, msg.angular_velocity_covariance, dt);
    msg.orientation = geometry_msgs::msg::Quaternion{};
    msg.orientation_covariance.fill(0);
    msg.orientation_covariance[0] = -1;
  }

  static Vec read(const geometry_msgs::msg::Vector3 & v) {return {v.x, v.y, v.z};}

private:
  static Vec triple(rclcpp::Node & node, const std::string & key)
  {
    const auto x = node.declare_parameter<std::vector<double>>(key, std::vector<double>(3, 0.0));
    if (x.size() != 3 || !Eigen::Map<const Vec>(x.data()).allFinite()) {
      throw std::invalid_argument(key);
    }
    return Eigen::Map<const Vec>(x.data());
  }

  struct Triad
  {
    Vec walk, bias;
    Mat transform;
    double tau;
    std::array<std::mt19937, 3> rng;

    void apply(geometry_msgs::msg::Vector3 & data, std::array<double, 9> & covariance, double dt)
    {
      // tau 为零采用 Kalibr 随机游走；正值采用 RotorS 的一阶相关偏置离散化。
      // 只使用传感器时间差，独立随机流保证开关一个轴不改变其他轴的序列。
      const double decay = tau > 0 ? std::exp(-dt / tau) : 1;
      const double duration = tau > 0 ? -0.5 * tau * std::expm1(-2 * dt / tau) : dt;
      for (int i = 0; i < 3; ++i) {
        if (walk[i] > 0 && dt > 0) {
          bias[i] = decay * bias[i] + walk[i] * std::sqrt(duration) *
            std::normal_distribution<double>{}(rng[i]);
        }
      }
      const Vec y = transform * read(data) + bias;
      data.x = y.x(); data.y = y.y(); data.z = y.z();
      // 此处只传播单帧测量协方差，慢变偏置由独立过程描述，不能当成白噪声。
      Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> cov(covariance.data());
      cov = (transform * cov * transform.transpose()).eval();
    }
  };
  Triad axes_[2];
  uint32_t seed_{};
};
}  // namespace single_vehicle_localization
