#ifndef SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace single_vehicle_localization
{

struct Particle
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double velocity{0.0};
  double weight{1.0};
};

struct StateEstimate
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double velocity{0.0};
  double covariance_x{0.0};
  double covariance_y{0.0};
  double covariance_yaw{0.0};
};

class ParticleFilterCore
{
public:
  explicit ParticleFilterCore(std::size_t count, std::uint32_t seed)
  : generator_(seed)
  {
    if (count == 0) {
      throw std::invalid_argument("粒子数必须大于零");
    }
    particles_.resize(count);
    reset_uniform_weights();
  }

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
      particle.velocity = std::max(0.0, velocity + velocity_noise(generator_));
    }
    reset_uniform_weights();
  }

  void set_particles(const std::vector<Particle> & particles)
  {
    if (particles.size() != particles_.size()) {
      throw std::invalid_argument("粒子数量与滤波器配置不一致");
    }
    particles_ = particles;
    normalize_weights();
  }

  void predict(
    double dt, double acceleration, double steering, double wheelbase,
    double acceleration_noise_stddev, double steering_noise_stddev,
    double max_steer = 0.5236)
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
      particle.x += particle.velocity * std::cos(particle.yaw) * dt;
      particle.y += particle.velocity * std::sin(particle.yaw) * dt;
      particle.yaw = normalize_angle(
        particle.yaw + particle.velocity / wheelbase * std::tan(noisy_steering) * dt);
      particle.velocity = std::clamp(
        particle.velocity + noisy_acceleration * dt, 0.0, 5.0);
      if (!is_finite(particle)) {
        particle = Particle{};
      }
    }
  }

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
      const double predicted_x = particle.x + antenna_offset * std::cos(particle.yaw);
      const double predicted_y = particle.y + antenna_offset * std::sin(particle.yaw);
      const double dx = gps_x - predicted_x;
      const double dy = gps_y - predicted_y;
      const double previous = std::log(std::max(particle.weight, 1e-300));
      const double log_weight = previous - 0.5 * (dx * dx + dy * dy) / variance;
      log_weights.push_back(log_weight);
      max_log_weight = std::max(max_log_weight, log_weight);
    }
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

  void apply_log_likelihood(const std::vector<double> & log_likelihoods)
  {
    if (log_likelihoods.size() != particles_.size()) {
      return;
    }
    double max_log_weight = -std::numeric_limits<double>::infinity();
    std::vector<double> combined;
    combined.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i) {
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

  double effective_sample_size() const
  {
    double sum_squares = 0.0;
    for (const auto & particle : particles_) {
      sum_squares += particle.weight * particle.weight;
    }
    return sum_squares > 0.0 ? 1.0 / sum_squares : 0.0;
  }

  void low_variance_resample()
  {
    std::vector<Particle> result;
    result.reserve(particles_.size());
    std::uniform_real_distribution<double> offset(0.0, 1.0 / particles_.size());
    const double start = offset(generator_);
    double cumulative = particles_[0].weight;
    std::size_t index = 0;
    for (std::size_t m = 0; m < particles_.size(); ++m) {
      const double target = start + static_cast<double>(m) / particles_.size();
      while (target > cumulative && index + 1 < particles_.size()) {
        ++index;
        cumulative += particles_[index].weight;
      }
      result.push_back(particles_[index]);
    }
    particles_ = std::move(result);
    reset_uniform_weights();
  }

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
    estimate.yaw = std::atan2(sin_sum, cos_sum);
    for (const auto & particle : particles_) {
      const double dx = particle.x - estimate.x;
      const double dy = particle.y - estimate.y;
      const double dyaw = normalize_angle(particle.yaw - estimate.yaw);
      estimate.covariance_x += particle.weight * dx * dx;
      estimate.covariance_y += particle.weight * dy * dy;
      estimate.covariance_yaw += particle.weight * dyaw * dyaw;
    }
    return estimate;
  }

  const std::vector<Particle> & particles() const {return particles_;}

  static double normalize_angle(double angle)
  {
    while (angle >= M_PI) {angle -= 2.0 * M_PI;}
    while (angle < -M_PI) {angle += 2.0 * M_PI;}
    return angle;
  }

private:
  static bool is_finite(const Particle & particle)
  {
    return std::isfinite(particle.x) && std::isfinite(particle.y) &&
           std::isfinite(particle.yaw) && std::isfinite(particle.velocity);
  }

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

  void reset_uniform_weights()
  {
    const double weight = 1.0 / particles_.size();
    for (auto & particle : particles_) {
      particle.weight = weight;
    }
  }

  std::vector<Particle> particles_;
  std::mt19937 generator_;
};

}  // namespace single_vehicle_localization

#endif  // SINGLE_VEHICLE_LOCALIZATION__PARTICLE_FILTER_CORE_HPP_
