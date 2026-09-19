#ifndef SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include "single_vehicle_localization/particle_filter_core.hpp"

namespace single_vehicle_localization
{
// 与 PF 共用状态定义和离散阿克曼模型；实测数据结果须说明标定限制。
class EkfCore
{
public:
  void initialize(double x, double y, double yaw, double velocity,
    double position_stddev, double yaw_stddev, double velocity_stddev)
  {
    if (!valid({x, y, yaw, velocity, position_stddev, yaw_stddev, velocity_stddev})) {
      return;
    }
    state_ << x, y, angle(yaw), std::clamp(velocity, 0.0, 5.0);
    covariance_.setZero();
    covariance_.diagonal() << position_stddev * position_stddev,
      position_stddev * position_stddev, yaw_stddev * yaw_stddev,
      velocity_stddev * velocity_stddev;
  }

  void predict(double dt, double acceleration, double steering, double wheelbase,
    double acceleration_noise, double steering_noise, double max_steer = 0.5236)
  {
    if (!valid({dt, acceleration, steering, wheelbase, acceleration_noise,
      steering_noise, max_steer}) || dt <= 0 || dt > 0.20 || wheelbase <= 0 ||
      max_steer < 0 || max_steer >= M_PI/2 || acceleration_noise < 0 || steering_noise < 0)
    {
      return;
    }
    const double yaw = state_(2), v = state_(3);
    const double delta = std::clamp(steering, -max_steer, max_steer);
    const double c = std::cos(yaw), s = std::sin(yaw), t = std::tan(delta);
    Eigen::Matrix4d f = Eigen::Matrix4d::Identity();
    f(0, 2) = -v*s*dt; f(0, 3) = c*dt;
    f(1, 2) = v*c*dt; f(1, 3) = s*dt; f(2, 3) = t*dt/wheelbase;
    Eigen::Matrix<double, 4, 2> g = Eigen::Matrix<double, 4, 2>::Zero();
    // PF 每次采样的是加速度和转角噪声，因此 Q 按 dt² 传播。
    g(3, 0) = dt; g(2, 1) = v*dt/(wheelbase*std::cos(delta)*std::cos(delta));
    Eigen::Matrix2d q = Eigen::Matrix2d::Zero();
    q.diagonal() << acceleration_noise*acceleration_noise, steering_noise*steering_noise;
    state_(0) += v*c*dt; state_(1) += v*s*dt;
    state_(2) = angle(yaw+v*t*dt/wheelbase);
    state_(3) = std::clamp(v+acceleration*dt, 0.0, 5.0);
    covariance_ = (f*covariance_*f.transpose()+g*q*g.transpose()).eval();
    symmetrize();
  }

  void blend_velocity_observation(double target, double gain)
  {
    if (!valid({target, gain})) {return;}
    gain = std::clamp(gain, 0.0, 1.0);
    state_(3) = (1-gain)*state_(3)+gain*std::clamp(target, 0.0, 5.0);
    // 命令是辅助输入而非实测轮速；保持与 PF 相同的确定性收缩。
    Eigen::Matrix4d f = Eigen::Matrix4d::Identity(); f(3, 3) = 1-gain;
    covariance_ = (f*covariance_*f.transpose()).eval();
  }

  void update_gps(double x, double y, double sigma, double offset)
  {
    if (!valid({x, y, sigma, offset})) {return;}
    sigma = std::max(0.05, std::abs(sigma));
    const double c = std::cos(state_(2)), s = std::sin(state_(2));
    Eigen::Matrix<double, 2, 4> h = Eigen::Matrix<double, 2, 4>::Zero();
    h(0, 0) = 1; h(1, 1) = 1; h(0, 2) = -offset*s; h(1, 2) = offset*c;
    const Eigen::Matrix2d r = Eigen::Matrix2d::Identity()*sigma*sigma;
    const Eigen::Matrix2d innovation = h*covariance_*h.transpose()+r;
    const auto ldlt = innovation.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return;}
    const Eigen::Matrix<double, 4, 2> k = ldlt.solve(h*covariance_).transpose();
    Eigen::Vector2d residual(x-state_(0)-offset*c, y-state_(1)-offset*s);
    state_ += k*residual;
    state_(2) = angle(state_(2)); state_(3) = std::clamp(state_(3), 0.0, 5.0);
    // Joseph 形式避免连续更新造成协方差非对称或负方差。
    const Eigen::Matrix4d a = Eigen::Matrix4d::Identity()-k*h;
    covariance_ = (a*covariance_*a.transpose()+k*r*k.transpose()).eval();
    symmetrize();
  }

  void update_range(double peer_x, double peer_y, double measured_range, double variance)
  {
    if (!valid({peer_x, peer_y, measured_range, variance}) ||
      measured_range <= 0.0 || variance <= 0.0)
    {
      return;
    }
    const double dx = state_(0) - peer_x;
    const double dy = state_(1) - peer_y;
    const double predicted = std::hypot(dx, dy);
    if (predicted < 1e-6) {return;}
    Eigen::RowVector4d h = Eigen::RowVector4d::Zero();
    h(0) = dx / predicted;
    h(1) = dy / predicted;
    const double s = (h * covariance_ * h.transpose())(0, 0) + variance;
    if (!std::isfinite(s) || s <= 0.0) {return;}
    const Eigen::Vector4d k = covariance_ * h.transpose() / s;
    state_ += k * (measured_range - predicted);
    state_(2) = angle(state_(2));
    state_(3) = std::clamp(state_(3), 0.0, 5.0);
    const Eigen::Matrix4d a = Eigen::Matrix4d::Identity() - k * h;
    covariance_ = (a * covariance_ * a.transpose() +
      k * variance * k.transpose()).eval();
    symmetrize();
  }

  StateEstimate estimate() const
  {
    return {state_(0), state_(1), state_(2), state_(3),
      covariance_(0, 0), covariance_(1, 1), covariance_(2, 2)};
  }
  const Eigen::Matrix4d & covariance() const {return covariance_;}

private:
  static bool valid(std::initializer_list<double> values)
  {
    return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
  }
  static double angle(double v)
  {
    v = std::atan2(std::sin(v), std::cos(v));
    return v >= M_PI ? v-2*M_PI : v;
  }
  void symmetrize() {covariance_ = (0.5*(covariance_+covariance_.transpose())).eval();}
  Eigen::Vector4d state_{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d covariance_{Eigen::Matrix4d::Zero()};
};
}  // namespace single_vehicle_localization
#endif  // SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_
