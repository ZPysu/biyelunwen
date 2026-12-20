#ifndef SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_

// ============================================================================
// 文件：particle_filter_core.hpp
// 功能：粒子滤波（Particle Filter）核心算法，不依赖 ROS，便于单元测试复用。
//
// 算法框架：序贯重要性重采样粒子滤波（SIR / Bootstrap Filter）
//   1) 预测 predict()   —— 按阿克曼运动学模型对每个粒子独立采样传播；
//   2) 更新 update_*()  —— 以高斯似然对粒子加权，支持 GPS 位置与多车距离观测；
//   3) 重采样 resample()—— 有效粒子数 Neff < N/2 时执行低方差重采样；
//   4) 输出 estimate()  —— 加权均值估计，航向采用圆周（sin/cos）平均。
//
// 状态向量：X = [x, y, theta, v]，控制量：U = [a, delta]
// 运动模型：
//   x'     = x + v*cos(theta)*dt
//   y'     = y + v*sin(theta)*dt
//   theta' = theta + (v/L)*tan(delta)*dt
//   v'     = v + a*dt
// 其中 L 为轴距，delta 为前轮转角，a 为纵向加速度（均含采样噪声）。
//
// 所有权重运算都在对数域完成，再做“减去最大值 + 指数归一化”
// （log-sum-exp 技巧），避免高斯似然连乘造成数值下溢。
// ============================================================================

#include <algorithm>
#include "veh_model_description/limits.hpp"
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace single_vehicle_localization
{

/// 单个粒子：一个可能的状态假设，weight 表示其归一化重要性权重。
struct Particle
{
  double x{0.0};         ///< 平面坐标 x（map 坐标系，单位 m）
  double y{0.0};         ///< 平面坐标 y（map 坐标系，单位 m）
  double yaw{0.0};       ///< 航向角 theta（rad，范围 [-pi, pi)）
  double velocity{0.0};  ///< 纵向速度 v（m/s，非负）
  double weight{1.0};    ///< 归一化权重（全体粒子权重之和为 1）
  double window_speed{0.0};  ///< 本窗采样平均速度 (m/s)
  double window_rate{0.0};   ///< 本窗采样横摆率 (rad/s)
};

/// 粒子集的加权状态估计结果（均值、方差）。
struct StateEstimate
{
  double x{0.0};               ///< x 的加权均值
  double y{0.0};               ///< y 的加权均值
  double yaw{0.0};             ///< 航向的圆周均值（而非线性均值）
  double velocity{0.0};        ///< 速度的加权均值
  double covariance_x{0.0};    ///< x 方向的加权方差
  double covariance_y{0.0};    ///< y 方向的加权方差
  double covariance_yaw{0.0};  ///< 航向的加权方差（角度差经环绕归一化）
  double covariance_xy{0.0};  ///< 平面位置互协方差
};

/// 粒子滤波器核心实现（纯 C++，无 ROS 依赖）。
/// 典型调用顺序：
///   initialize() -> [ predict() -> update_gps()/update_range() ->
///                     low_variance_resample() ] 循环 -> estimate()
class ParticleFilterCore
{
public:
  /// 构造滤波器：分配固定数量的粒子，初始权重设为均匀分布 1/N。
  /// @param count 粒子数 N，必须大于 0
  /// @param seed  随机数种子，固定种子可保证实验可复现
  explicit ParticleFilterCore(std::size_t count, std::uint32_t seed)
  : generator_(seed)
  {
    if (count == 0) {
      throw std::invalid_argument("粒子数必须大于零");
    }
    particles_.resize(count);
    reset_uniform_weights();
  }

  /// 在给定初始状态附近以高斯分布初始化全部粒子。
  /// @param x,y,yaw,velocity    初始状态均值
  /// @param position_stddev     位置初始标准差（m）
  /// @param yaw_stddev          航向初始标准差（rad）
  /// @param velocity_stddev     速度初始标准差（m/s）
  void initialize(
    double x, double y, double yaw, double velocity,
    double position_stddev, double yaw_stddev, double velocity_stddev)
  {
    std::normal_distribution<double> position_noise(0.0, std::max(0.0, position_stddev));
    std::normal_distribution<double> yaw_noise(0.0, std::max(0.0, yaw_stddev));
    std::normal_distribution<double> velocity_noise(0.0, std::max(0.0, velocity_stddev));
    for (auto & particle : particles_) {
      particle.x = x + position_noise(generator_);
      particle.y = y + position_noise(generator_);
      particle.yaw = normalize_angle(yaw + yaw_noise(generator_));
      // 速度非负：采样后截断到 0 以上
      particle.velocity = std::max(0.0, velocity + velocity_noise(generator_));
    }
    reset_uniform_weights();
  }

  /// 直接以外部给定的粒子集替换内部粒子集（用于状态导入/测试），权重随后归一化。
  void set_particles(const std::vector<Particle> & particles)
  {
    if (particles.size() != particles_.size()) {
      throw std::invalid_argument("粒子数量与滤波器配置不一致");
    }
    particles_ = particles;
    normalize_weights();
  }

  /// 预测步：按离散阿克曼运动模型对每个粒子独立传播一步。
  ///
  /// 每个粒子采样各自的加速度与转角噪声：
  ///   a_i     = a + N(0, sigma_a^2)
  ///   delta_i = clamp(delta + N(0, sigma_delta^2), -max_steer, max_steer)
  /// 再代入运动模型积分 dt。
  ///
  /// dt 有效性检查：仅接受 (0, 0.20] 秒的步长；异常 dt（时钟跳变、
  /// 数据中断等）直接忽略本帧，防止超长外推导致状态发散。
  ///
  /// @param dt                   时间步长（s）
  /// @param acceleration         纵向加速度输入（m/s^2）
  /// @param steering             前轮转角输入（rad）
  /// @param wheelbase            轴距 L（m）
  /// @param acceleration_noise_stddev 加速度过程噪声标准差
  /// @param steering_noise_stddev     转角过程噪声标准差
  /// @param max_steer            前轮转角限幅（rad）
  void predict(
    double dt, double acceleration, double steering, double wheelbase,
    double acceleration_noise_stddev, double steering_noise_stddev,
    double max_steer = inspection_vehicle::max_center())
  {
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.20 || wheelbase <= 0.0) {
      return;
    }
    std::normal_distribution<double> acceleration_noise(0.0, std::max(0.0, acceleration_noise_stddev));
    std::normal_distribution<double> steering_noise(0.0, std::max(0.0, steering_noise_stddev));
    for (auto & particle : particles_) {
      const double noisy_acceleration = acceleration + acceleration_noise(generator_);
      const double noisy_steering = std::clamp(
        steering + steering_noise(generator_), -max_steer, max_steer);
      // 运动模型前向积分（欧拉法）：
      //   x += v*cos(theta)*dt, y += v*sin(theta)*dt
      //   theta += (v/L)*tan(delta)*dt, v += a*dt
      particle.x += particle.velocity * std::cos(particle.yaw) * dt;
      particle.y += particle.velocity * std::sin(particle.yaw) * dt;
      particle.yaw = normalize_angle(
        particle.yaw + particle.velocity / wheelbase * std::tan(noisy_steering) * dt);
      particle.velocity = std::clamp(
        particle.velocity + noisy_acceleration * dt, 0.0, 5.0);
      // 数值保护：出现 NaN/Inf 的粒子重置为零状态，避免污染后续加权
      if (!is_finite(particle)) {
        particle = Particle{};
      }
    }
  }

  // 同一窗口只采样一次。窗内观测引起重采样时，子粒子继承余下的运动。
  void begin_window(double speed, double speed_sigma, double rate, double rate_sigma)
  {
    std::normal_distribution<double> normal(0.0, 1.0);
    for (auto & p : particles_) {
      p.window_speed = speed + speed_sigma * normal(generator_);
      p.window_rate = rate + rate_sigma * normal(generator_);
    }
  }

  // 编码器约束整窗路程，匀加速近似给出窗内速度及末速。
  // 横摆率在窗内取均值，积分线性速度和旋转方向，分段与一次传播等价。
  void advance_window(double from, double to, double duration, double accel)
  {
    const double dt = to - from;
    if (dt <= 0.0) {return;}
    for (auto & p : particles_) {
      move_in_window(p, from, to, duration, accel);
      p.velocity = std::max(0.0, p.window_speed + accel * (to - 0.5 * duration));
    }
  }

  // 同一积分也可从窗末沿原轨迹回到测距时刻。只移动粒子副本，不改变原窗末状态。
  static void move_in_window(Particle & p, double from, double to, double duration, double accel)
  {
    const double dt = to - from;
    const double half = 0.5 * p.window_rate * dt;
    const double mid = p.yaw + half;
    const double speed = p.window_speed + 0.5 * accel * (from + to - duration);
    const bool small = std::abs(half) < 1e-4;
    const double sinc = small ? 1.0 - half * half / 6.0 : std::sin(half) / half;
    const double along = speed * dt * sinc;
    const double across = 0.5 * accel * dt * dt *
      (small ? half / 3.0 : (sinc - std::cos(half)) / half);
    p.x += along * std::cos(mid) - across * std::sin(mid);
    p.y += along * std::sin(mid) + across * std::cos(mid);
    p.yaw = normalize_angle(p.yaw + 2.0 * half);
  }

  // 用更新前的天线粒子云计算二维新息。预测离散度只参与新息归一化，
  // 逐粒子似然仍仅使用调整后的观测方差，避免重复计入预测不确定性。
  double gps_nis(double x, double y, double arm, double variance) const
  {
    double mx = 0.0, my = 0.0;
    for (const auto & p : particles_) {
      mx += p.weight * (p.x + arm * std::cos(p.yaw));
      my += p.weight * (p.y + arm * std::sin(p.yaw));
    }
    double xx = variance, yy = variance, xy = 0.0;
    for (const auto & p : particles_) {
      const double dx = p.x + arm * std::cos(p.yaw) - mx;
      const double dy = p.y + arm * std::sin(p.yaw) - my;
      xx += p.weight * dx * dx;
      yy += p.weight * dy * dy;
      xy += p.weight * dx * dy;
    }
    const double dx = x - mx, dy = y - my;
    const double nis = (yy * dx * dx - 2.0 * xy * dx * dy + xx * dy * dy) /
      (xx * yy - xy * xy);
    return nis;
  }

  /// 速度观测混合（/cmd_vel 指令作为辅助速度约束，而非真实轮速观测）。
  /// 对每个粒子执行凸组合：v_i = (1-gain)*v_i + gain*v_target。
  /// gain=0 表示完全忽略指令，gain=1 表示直接用指令覆盖粒子速度。
  /// @param target_velocity 目标速度（m/s）
  /// @param gain            混合增益（截断到 [0,1]）
  void blend_velocity_observation(double target_velocity, double gain)
  {
    if (!std::isfinite(target_velocity) || !std::isfinite(gain)) {
      return;
    }
    const double safe_target = std::clamp(target_velocity, 0.0, 5.0);
    const double safe_gain = std::clamp(gain, 0.0, 1.0);
    for (auto & particle : particles_) {
      particle.velocity = (1.0 - safe_gain) * particle.velocity + safe_gain * safe_target;
    }
  }

  /// GPS 位置观测更新（二维高斯似然加权）。
  ///
  /// 观测模型包含天线杠杆臂补偿：GPS 天线相对后轴中心有偏移 d，
  /// 因此粒子预测的天线位置为：
  ///   h_x = x + d*cos(theta)
  ///   h_y = y + d*sin(theta)
  /// 对数权重增量（各向同性高斯，方差 sigma^2）：
  ///   log w_i += -0.5 * ((z_x - h_x_i)^2 + (z_y - h_y_i)^2) / sigma^2
  /// 随后做 log-sum-exp 归一化。
  ///
  /// @param gps_x,gps_y      GPS 观测（map 系，m）
  /// @param sigma            观测标准差（m，下限保护 0.05）
  /// @param antenna_offset   天线相对后轴中心的纵向偏移 d（m）
  void update_gps(double gps_x, double gps_y, double sigma, double antenna_offset)
  {
    if (!std::isfinite(gps_x) || !std::isfinite(gps_y)) {
      return;
    }
    const double safe_sigma = std::max(0.05, std::abs(sigma));
    const double variance = safe_sigma * safe_sigma;
    std::vector<double> log_weights;
    log_weights.reserve(particles_.size());
    double max_log_weight = -std::numeric_limits<double>::infinity();
    for (const auto & particle : particles_) {
      // 杠杆臂补偿：把粒子状态（后轴中心）投影到天线安装位置
      const double predicted_x = particle.x + antenna_offset * std::cos(particle.yaw);
      const double predicted_y = particle.y + antenna_offset * std::sin(particle.yaw);
      const double dx = gps_x - predicted_x;
      const double dy = gps_y - predicted_y;
      // 对数域累乘权重：log(w * likelihood)，防止小概率连乘下溢
      const double previous = std::log(std::max(particle.weight, 1e-300));
      const double log_weight = previous - 0.5 * (dx * dx + dy * dy) / variance;
      log_weights.push_back(log_weight);
      max_log_weight = std::max(max_log_weight, log_weight);
    }
    // log-sum-exp 归一化：先减最大值再取指数，保证数值稳定
    double sum = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
      particles_[i].weight = std::exp(log_weights[i] - max_log_weight);
      sum += particles_[i].weight;
    }
    if (!std::isfinite(sum) || sum <= 0.0) {
      reset_uniform_weights();
      return;
    }
    for (auto & particle : particles_) {
      particle.weight /= sum;
    }
  }

  /// 通用对数似然注入：将外部计算好的逐粒子对数似然与现有权重相乘并归一化。
  /// LiDAR 似然场等观测模型通过此接口参与权重更新，避免为每种传感器
  /// 单独实现一套加权逻辑。
  /// @param log_likelihoods 长度为 N 的逐粒子对数似然向量
  void apply_log_likelihood(const std::vector<double> & log_likelihoods)
  {
    if (log_likelihoods.size() != particles_.size()) {
      return;
    }
    double max_log_weight = -std::numeric_limits<double>::infinity();
    std::vector<double> combined;
    combined.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i) {
      // 权重对数 + 观测对数似然（log(w_i) + log p(z|X_i)）
      const double value = std::log(std::max(particles_[i].weight, 1e-300)) +
        log_likelihoods[i];
      combined.push_back(value);
      max_log_weight = std::max(max_log_weight, value);
    }
    double sum = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
      particles_[i].weight = std::exp(combined[i] - max_log_weight);
      sum += particles_[i].weight;
    }
    if (!std::isfinite(sum) || sum <= 0.0) {
      reset_uniform_weights();
      return;
    }
    for (auto & particle : particles_) {
      particle.weight /= sum;
    }
  }

  /// 车间距离观测更新（多车协同定位）。
  /// 观测模型：r = sqrt((x - x_j)^2 + (y - y_j)^2) + 噪声
  /// 逐粒子对数似然：log p = -0.5 * (r_measured - r_predicted_i)^2 / variance
  /// 计算完成后通过 apply_log_likelihood() 统一归一化。
  ///
  /// @param peer_x,peer_y    邻车位置（map 系，m）
  /// @param measured_range   车间距离观测值（m，必须为正）
  /// @param variance         距离观测方差（m^2，通常含 UWB 噪声与邻车位置不确定度）
  void update_range(double peer_x, double peer_y, double measured_range, double variance)
  {
    if (!std::isfinite(peer_x) || !std::isfinite(peer_y) ||
      !std::isfinite(measured_range) || !std::isfinite(variance) ||
      measured_range <= 0.0 || variance <= 0.0)
    {
      return;
    }
    std::vector<double> log_likelihoods;
    log_likelihoods.reserve(particles_.size());
    for (const auto & particle : particles_) {
      const double expected = std::hypot(particle.x - peer_x, particle.y - peer_y);
      const double residual = measured_range - expected;
      log_likelihoods.push_back(-0.5 * residual * residual / variance);
    }
    apply_log_likelihood(log_likelihoods);
  }

  /// 有效粒子数（Effective Sample Size, Neff）：Neff = 1 / sum(w_i^2)。
  /// Neff 越小说明权重越集中、粒子退化越严重。工程上常以 Neff < N/2
  /// 作为触发重采样的判据。
  double effective_sample_size() const
  {
    double sum_squares = 0.0;
    for (const auto & particle : particles_) {
      sum_squares += particle.weight * particle.weight;
    }
    return sum_squares > 0.0 ? 1.0 / sum_squares : 0.0;
  }

  /// 低方差重采样（Low-Variance Resampling，也称系统重采样）。
  ///
  /// 算法：只抽取一个随机起点 start ~ U(0, 1/N)，随后按固定步长 1/N
  /// 沿累积权重曲线等间隔取 N 个样本，使每个粒子被复制的次数与其
  /// 权重成正比，且总样本数精确等于 N。
  /// 相比多项式重采样的逐粒子独立抽样，本方法方差更低、计算量为 O(N)。
  void low_variance_resample()
  {
    std::vector<Particle> result;
    result.reserve(particles_.size());
    std::uniform_real_distribution<double> offset(0.0, 1.0 / particles_.size());
    const double start = offset(generator_);
    double cumulative = particles_[0].weight;
    std::size_t index = 0;
    for (std::size_t m = 0; m < particles_.size(); ++m) {
      // 第 m 个采样点的累积权重位置
      const double target = start + static_cast<double>(m) / particles_.size();
      while (target > cumulative && index + 1 < particles_.size()) {
        ++index;
        cumulative += particles_[index].weight;
      }
      result.push_back(particles_[index]);
    }
    particles_ = std::move(result);
    // 重采样后粒子被复制，权重重新置为均匀分布
    reset_uniform_weights();
  }

  /// 加权状态估计。
  ///
  /// 位置与速度取加权算术均值：
  ///   x_hat = sum(w_i * x_i)
  /// 航向不能直接线性平均（+pi 与 -pi 相邻），改用圆周均值：
  ///   yaw_hat = atan2(sum(w_i*sin(yaw_i)), sum(w_i*cos(yaw_i)))
  /// 方差以估计值为中心做加权二阶矩；航向差先经 normalize_angle 环绕处理。
  StateEstimate estimate() const
  {
    StateEstimate estimate;
    double sin_sum = 0.0;
    double cos_sum = 0.0;
    for (const auto & particle : particles_) {
      estimate.x += particle.weight * particle.x;
      estimate.y += particle.weight * particle.y;
      estimate.velocity += particle.weight * particle.velocity;
      sin_sum += particle.weight * std::sin(particle.yaw);
      cos_sum += particle.weight * std::cos(particle.yaw);
    }
    // 圆周均值：对 sin/cos 加权求和后取 atan2
    estimate.yaw = std::atan2(sin_sum, cos_sum);
    for (const auto & particle : particles_) {
      const double dx = particle.x - estimate.x;
      const double dy = particle.y - estimate.y;
      const double dyaw = normalize_angle(particle.yaw - estimate.yaw);
      estimate.covariance_x += particle.weight * dx * dx;
      estimate.covariance_y += particle.weight * dy * dy;
      estimate.covariance_xy += particle.weight * dx * dy;
      estimate.covariance_yaw += particle.weight * dyaw * dyaw;
    }
    return estimate;
  }

  /// 只读访问内部粒子集（用于发布粒子云可视化）。
  const std::vector<Particle> & particles() const {return particles_;}

  /// 把角度归一化到 [-pi, pi) 区间。
  static double normalize_angle(double angle)
  {
    while (angle >= M_PI) {angle -= 2.0 * M_PI;}
    while (angle < -M_PI) {angle += 2.0 * M_PI;}
    return angle;
  }

private:
  /// 检查粒子各分量是否为有限值（排除 NaN/Inf）。
  static bool is_finite(const Particle & particle)
  {
    return std::isfinite(particle.x) && std::isfinite(particle.y) &&
           std::isfinite(particle.yaw) && std::isfinite(particle.velocity);
  }

  /// 归一化权重：过滤非正/非有限权重后按总和归一；总和非法则退回均匀分布。
  void normalize_weights()
  {
    double sum = 0.0;
    for (const auto & particle : particles_) {
      sum += std::isfinite(particle.weight) && particle.weight > 0.0 ? particle.weight : 0.0;
    }
    if (sum <= 0.0 || !std::isfinite(sum)) {
      reset_uniform_weights();
      return;
    }
    for (auto & particle : particles_) {
      particle.weight = std::max(0.0, particle.weight) / sum;
    }
  }

  /// 将所有权重重置为均匀分布 1/N。
  void reset_uniform_weights()
  {
    const double weight = 1.0 / particles_.size();
    for (auto & particle : particles_) {
      particle.weight = weight;
    }
  }

  std::vector<Particle> particles_;  ///< 粒子集合（固定长度 N）
  std::mt19937 generator_;           ///< 梅森旋转伪随机数发生器（可复现）
};

}  // namespace single_vehicle_localization

#endif  // SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_