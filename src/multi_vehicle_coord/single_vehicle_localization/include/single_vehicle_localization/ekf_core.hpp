#ifndef SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_
#include <Eigen/Dense>
#include <algorithm>
#include "veh_model_description/limits.hpp"
#include <cmath>
#include "single_vehicle_localization/particle_filter_core.hpp"

namespace single_vehicle_localization
{
// ============================================================================
// 文件：ekf_core.hpp
// 功能：扩展卡尔曼滤波（EKF）基线，与粒子滤波共用状态定义与离散阿克曼
//       运动模型，用于论文中 EKF 与 PF 的对照实验。
//
// 状态向量：X = [x, y, theta, v]^T（4 维），协方差矩阵 P（4x4）。
// 预测步：
//   X_k = f(X_{k-1}, U_k)
//   P_k = F * P_{k-1} * F^T + G * Q * G^T
// F 为 f 对状态的雅可比矩阵（解析推导），G 为噪声输入矩阵，
// Q = diag(sigma_a^2, sigma_delta^2) 为控制噪声协方差。
// 更新步（GPS 位置观测，含杠杆臂补偿）：
//   K = P H^T (H P H^T + R)^{-1}
//   X = X + K (z - h(X))
//   P = (I - K H) P (I - K H)^T + K R K^T   （Joseph 形式）
// Joseph 形式可保证协方差矩阵在数值上始终对称半正定。
// ============================================================================

// 与 PF 共用状态定义和离散阿克曼模型；实测数据结果须说明标定限制。
class EkfCore
{
public:
  /// 初始化状态均值与协方差（对角阵）。
  /// @param x,y,yaw,velocity    初始状态
  /// @param position_stddev     位置初始标准差（m）
  /// @param yaw_stddev          航向初始标准差（rad）
  /// @param velocity_stddev     速度初始标准差（m/s）
  void initialize(double x, double y, double yaw, double velocity,
    double position_stddev, double yaw_stddev, double velocity_stddev)
  {
    if (!valid({x, y, yaw, velocity, position_stddev, yaw_stddev, velocity_stddev})) {
      return;
    }
    state_ << x, y, angle(yaw), std::clamp(velocity, 0.0, 5.0);
    covariance_.setZero();
    // 初始协方差：对角元为各状态标准差的平方
    covariance_.diagonal() << position_stddev * position_stddev,
      position_stddev * position_stddev, yaw_stddev * yaw_stddev,
      velocity_stddev * velocity_stddev;
  }

  /// 预测步：非线性状态传播 + 协方差线性化传播。
  ///
  /// 状态方程（与 PF 相同的离散阿克曼模型）：
  ///   x' = x + v*cos(theta)*dt
  ///   y' = y + v*sin(theta)*dt
  ///   theta' = theta + v*tan(delta)*dt / L
  ///   v' = v + a*dt
  /// 雅可比 F = df/dX：
  ///   F(0,2) = -v*sin(theta)*dt, F(0,3) = cos(theta)*dt
  ///   F(1,2) =  v*cos(theta)*dt, F(1,3) = sin(theta)*dt
  ///   F(2,3) = tan(delta)*dt/L
  /// 噪声矩阵 G = df/d[a, delta]，Q 为控制噪声协方差。
  ///
  /// @param dt                   步长（s，仅接受 (0, 0.20]）
  /// @param acceleration         纵向加速度（m/s^2）
  /// @param steering             前轮转角（rad）
  /// @param wheelbase            轴距 L（m）
  /// @param acceleration_noise   加速度噪声标准差
  /// @param steering_noise       转角噪声标准差
  /// @param max_steer            转角限幅（rad）
  void predict(double dt, double acceleration, double steering, double wheelbase,
    double acceleration_noise, double steering_noise, double max_steer = inspection_vehicle::max_center())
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
    // 状态转移雅可比 F（解析偏导）
    Eigen::Matrix4d f = Eigen::Matrix4d::Identity();
    f(0, 2) = -v*s*dt; f(0, 3) = c*dt;
    f(1, 2) = v*c*dt; f(1, 3) = s*dt; f(2, 3) = t*dt/wheelbase;
    // 噪声输入矩阵 G：加速度进入 v 通道，转角经 sec^2(delta) 进入航向通道
    Eigen::Matrix<double, 4, 2> g = Eigen::Matrix<double, 4, 2>::Zero();
    // PF 每次采样的是加速度和转角噪声，因此 Q 按 dt² 传播。
    g(3, 0) = dt; g(2, 1) = v*dt/(wheelbase*std::cos(delta)*std::cos(delta));
    Eigen::Matrix2d q = Eigen::Matrix2d::Zero();
    q.diagonal() << acceleration_noise*acceleration_noise, steering_noise*steering_noise;
    // 非线性状态传播
    state_(0) += v*c*dt; state_(1) += v*s*dt;
    state_(2) = angle(yaw+v*t*dt/wheelbase);
    state_(3) = std::clamp(v+acceleration*dt, 0.0, 5.0);
    // 协方差传播：P = F P F^T + G Q G^T
    covariance_ = (f*covariance_*f.transpose()+g*q*g.transpose()).eval();
    symmetrize();
  }

  /// 速度观测混合：与 PF 的 blend_velocity_observation 语义一致，
  /// 对速度状态执行凸组合并同步收缩其协方差。
  /// @param target 目标速度（m/s）
  /// @param gain   混合增益（截断到 [0,1]）
  void blend_velocity_observation(double target, double gain)
  {
    if (!valid({target, gain})) {return;}
    gain = std::clamp(gain, 0.0, 1.0);
    state_(3) = (1-gain)*state_(3)+gain*std::clamp(target, 0.0, 5.0);
    // 命令是辅助输入而非实测轮速；保持与 PF 相同的确定性收缩。
    Eigen::Matrix4d f = Eigen::Matrix4d::Identity(); f(3, 3) = 1-gain;
    covariance_ = (f*covariance_*f.transpose()).eval();
  }

  /// GPS 位置观测更新（EKF 标准更新，含天线杠杆臂补偿）。
  ///
  /// 观测模型：
  ///   h(X) = [x + d*cos(theta), y + d*sin(theta)]^T
  /// 观测雅可比 H = dh/dX（2x4）：
  ///   H(0,0)=1, H(1,1)=1,
  ///   H(0,2)=-d*sin(theta), H(1,2)=d*cos(theta)
  /// 观测噪声 R = sigma^2 * I2。
  ///
  /// @param x,y     GPS 观测坐标（map 系，m）
  /// @param sigma   观测标准差（m，下限保护 0.05）
  /// @param offset  天线相对后轴中心的纵向偏移 d（m）
  void update_gps(double x, double y, double sigma, double offset)
  {
    if (!valid({x, y, sigma, offset})) {return;}
    sigma = std::max(0.05, std::abs(sigma));
    const double c = std::cos(state_(2)), s = std::sin(state_(2));
    // 观测雅可比 H（2x4）
    Eigen::Matrix<double, 2, 4> h = Eigen::Matrix<double, 2, 4>::Zero();
    h(0, 0) = 1; h(1, 1) = 1; h(0, 2) = -offset*s; h(1, 2) = offset*c;
    const Eigen::Matrix2d r = Eigen::Matrix2d::Identity()*sigma*sigma;
    // 新息协方差 S = H P H^T + R，用 LDLT 分解求解增益，失败则跳过本次更新
    const Eigen::Matrix2d innovation = h*covariance_*h.transpose()+r;
    const auto ldlt = innovation.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return;}
    const Eigen::Matrix<double, 4, 2> k = ldlt.solve(h*covariance_).transpose();
    // 新息：观测值 - 预测观测值（天线位置预测含杠杆臂）
    Eigen::Vector2d residual(x-state_(0)-offset*c, y-state_(1)-offset*s);
    state_ += k*residual;
    state_(2) = angle(state_(2)); state_(3) = std::clamp(state_(3), 0.0, 5.0);
    // Joseph 形式避免连续更新造成协方差非对称或负方差。
    const Eigen::Matrix4d a = Eigen::Matrix4d::Identity()-k*h;
    covariance_ = (a*covariance_*a.transpose()+k*r*k.transpose()).eval();
    symmetrize();
  }

  /// 车间距离观测更新（多车协同定位，与 PF 的 update_range 对应）。
  ///
  /// 观测模型：r = sqrt((x-x_j)^2 + (y-y_j)^2)，观测雅可比：
  ///   H = [(x-x_j)/r, (y-y_j)/r, 0, 0]
  /// 采用标量 EKF 更新，协方差同样使用 Joseph 形式。
  ///
  /// @param peer_x,peer_y  邻车位置（map 系，m）
  /// @param measured_range 距离观测（m，必须为正）
  /// @param variance       距离观测方差（m^2，必须为正）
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
    // 距离观测的雅可比（1x4）：只有位置分量参与
    Eigen::RowVector4d h = Eigen::RowVector4d::Zero();
    h(0) = dx / predicted;
    h(1) = dy / predicted;
    const double s = (h * covariance_ * h.transpose())(0, 0) + variance;
    if (!std::isfinite(s) || s <= 0.0) {return;}
    const Eigen::Vector4d k = covariance_ * h.transpose() / s;
    state_ += k * (measured_range - predicted);
    state_(2) = angle(state_(2));
    state_(3) = std::clamp(state_(3), 0.0, 5.0);
    // Joseph 形式协方差更新
    const Eigen::Matrix4d a = Eigen::Matrix4d::Identity() - k * h;
    covariance_ = (a * covariance_ * a.transpose() +
      k * variance * k.transpose()).eval();
    symmetrize();
  }

  /// 输出当前状态估计（均值与位置/航向方差）。
  StateEstimate estimate() const
  {
    return {state_(0), state_(1), state_(2), state_(3),
      covariance_(0, 0), covariance_(1, 1), covariance_(2, 2)};
  }
  /// 只读访问完整 4x4 协方差矩阵（用于发布带协方差的位姿）。
  const Eigen::Matrix4d & covariance() const {return covariance_;}

private:
  /// 检查输入参数是否全部为有限值。
  static bool valid(std::initializer_list<double> values)
  {
    return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
  }
  /// 角度归一化到 [-pi, pi)。
  static double angle(double v)
  {
    v = std::atan2(std::sin(v), std::cos(v));
    return v >= M_PI ? v-2*M_PI : v;
  }
  /// 对称化协方差矩阵，抵消浮点运算引入的微小非对称。
  void symmetrize() {covariance_ = (0.5*(covariance_+covariance_.transpose())).eval();}
  Eigen::Vector4d state_{Eigen::Vector4d::Zero()};      ///< 状态向量 [x, y, theta, v]
  Eigen::Matrix4d covariance_{Eigen::Matrix4d::Zero()}; ///< 状态协方差矩阵 P
};
}  // namespace single_vehicle_localization
#endif  // SINGLE_VEHICLE_LOCALIZATION__EKF_CORE_HPP_