#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "single_vehicle_localization/ekf_core.hpp"
#include "single_vehicle_localization/particle_filter_core.hpp"

namespace
{
using single_vehicle_localization::EkfCore;
using single_vehicle_localization::ParticleFilterCore;
using single_vehicle_localization::StateEstimate;

constexpr double kWheelbase = 0.4;
constexpr double kMaxSteer = 0.5236;
constexpr double kGnssSigma = 2.0;
constexpr double kUwbSigma = 0.30;
constexpr std::uint32_t kNoiseSeed = 20260919;

struct FilterSet
{
  explicit FilterSet(std::uint32_t seed) : pf(500, seed) {}
  ParticleFilterCore pf;
  EkfCore ekf;
};

struct Robot
{
  explicit Robot(std::uint32_t seed) : local(seed), cooperative(seed) {}
  FilterSet local;
  FilterSet cooperative;
  bool initialized{false};
  double velocity{0.0};
  double velocity_yaw{0.0};
  double imu_yaw{0.0};
  bool has_imu_yaw{false};
  std::int64_t last_imu_ns{0};
  std::int64_t last_output_slot{-1};
  std::int64_t last_local_ns{0};
  std::int64_t last_gnss_second{-1};
  std::array<std::int64_t, 3> last_uwb_slot{{-1, -1, -1}};
  std::uint64_t accepted_uwb{0};
};

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {fields.push_back(field);}
  return fields;
}

int vehicle_index(const std::string & name)
{
  if (name == "veh1") {return 0;}
  if (name == "veh2") {return 1;}
  if (name == "veh3") {return 2;}
  return -1;
}

void initialize(FilterSet & filters, double x, double y, double yaw, double velocity)
{
  filters.pf.initialize(x, y, yaw, velocity, kGnssSigma, 0.25, 0.2);
  filters.ekf.initialize(x, y, yaw, velocity, kGnssSigma, 0.25, 0.2);
}

void predict(FilterSet & filters, double dt, double acceleration, double yaw_rate)
{
  const double pf_velocity = filters.pf.estimate().velocity;
  const double ekf_velocity = filters.ekf.estimate().velocity;
  const double pf_steer = std::clamp(
    std::atan(kWheelbase * yaw_rate / std::max(pf_velocity, 0.05)), -kMaxSteer, kMaxSteer);
  const double ekf_steer = std::clamp(
    std::atan(kWheelbase * yaw_rate / std::max(ekf_velocity, 0.05)), -kMaxSteer, kMaxSteer);
  filters.pf.predict(dt, acceleration, pf_steer, kWheelbase, 0.10, 0.02, kMaxSteer);
  filters.ekf.predict(dt, acceleration, ekf_steer, kWheelbase, 0.10, 0.02, kMaxSteer);
}

void update_gnss(FilterSet & filters, double x, double y)
{
  filters.pf.update_gps(x, y, kGnssSigma, 0.0);
  if (filters.pf.effective_sample_size() < 250.0) {
    filters.pf.low_variance_resample();
  }
  filters.ekf.update_gps(x, y, kGnssSigma, 0.0);
}

void write_estimate(
  std::ostream & output, std::int64_t stamp_ns, int vehicle,
  const char * method, const StateEstimate & estimate, std::uint64_t uwb_count)
{
  output << stamp_ns << ",veh" << vehicle + 1 << ',' << method << ','
         << estimate.x << ',' << estimate.y << ',' << estimate.yaw << ','
         << estimate.velocity << ',' << estimate.covariance_x << ','
         << estimate.covariance_y << ',' << uwb_count << '\n';
}

void publish_robot(std::ostream & output, std::int64_t stamp_ns, int index, const Robot & robot)
{
  write_estimate(output, stamp_ns, index, "pf_local", robot.local.pf.estimate(), 0);
  write_estimate(output, stamp_ns, index, "pf_coop",
    robot.cooperative.pf.estimate(), robot.accepted_uwb);
  write_estimate(output, stamp_ns, index, "ekf_local", robot.local.ekf.estimate(), 0);
  write_estimate(output, stamp_ns, index, "ekf_coop",
    robot.cooperative.ekf.estimate(), robot.accepted_uwb);
}

void update_range(Robot & source, const Robot & peer, double range)
{
  const auto local_peer_pf = peer.local.pf.estimate();
  const auto local_peer_ekf = peer.local.ekf.estimate();
  const auto coop_pf = source.cooperative.pf.estimate();
  const auto coop_ekf = source.cooperative.ekf.estimate();
  const double pf_variance = kUwbSigma * kUwbSigma +
    std::max(0.0, local_peer_pf.covariance_x) +
    std::max(0.0, local_peer_pf.covariance_y);
  const double ekf_variance = kUwbSigma * kUwbSigma +
    std::max(0.0, local_peer_ekf.covariance_x) +
    std::max(0.0, local_peer_ekf.covariance_y);
  const double pf_expected = std::hypot(
    coop_pf.x - local_peer_pf.x, coop_pf.y - local_peer_pf.y);
  const double ekf_expected = std::hypot(
    coop_ekf.x - local_peer_ekf.x, coop_ekf.y - local_peer_ekf.y);
  bool accepted = false;
  if (std::abs(range - pf_expected) <= std::max(5.0, 5.0 * std::sqrt(pf_variance))) {
    source.cooperative.pf.update_range(
      local_peer_pf.x, local_peer_pf.y, range, pf_variance);
    if (source.cooperative.pf.effective_sample_size() < 250.0) {
      source.cooperative.pf.low_variance_resample();
    }
    accepted = true;
  }
  if (std::abs(range - ekf_expected) <= std::max(5.0, 5.0 * std::sqrt(ekf_variance))) {
    source.cooperative.ekf.update_range(
      local_peer_ekf.x, local_peer_ekf.y, range, ekf_variance);
    accepted = true;
  }
  if (accepted) {++source.accepted_uwb;}
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 7) {
    std::cerr << "usage: s3e_replay events.csv estimates.csv alpha_id bob_id carol_id fixed_seed\n";
    return 2;
  }
  try {
    const std::array<int, 3> node_ids{
      std::stoi(argv[3]), std::stoi(argv[4]), std::stoi(argv[5])};
    // 固定噪声种子作为运行参数保存，防止误用不同的噪声实现。
    if (std::stoi(argv[6]) != static_cast<int>(kNoiseSeed)) {
      throw std::invalid_argument("noise seed must match the recorded fixed seed");
    }
    std::ifstream input(argv[1]);
    std::ofstream output(argv[2]);
    std::ofstream gnss_output(std::string(argv[2]) + ".gnss.csv");
    if (!input || !output || !gnss_output) {
      throw std::runtime_error("cannot open replay input/output");
    }
    gnss_output << "stamp_ns,vehicle,raw_east,raw_north,proxy_east,proxy_north\n";
    gnss_output << std::setprecision(16);
    output << "stamp_ns,vehicle,method,x,y,yaw,velocity,covariance_x,covariance_y,uwb_updates\n";
    output << std::setprecision(16);
    std::array<Robot, 3> robots{Robot(42), Robot(43), Robot(44)};
    std::mt19937 generator(kNoiseSeed);
    std::normal_distribution<double> noise(0.0, kGnssSigma);
    std::string line;
    std::getline(input, line);
    std::uint64_t records = 0, gnss_samples = 0;
    while (std::getline(input, line)) {
      const auto fields = split(line);
      if (fields.size() != 9) {throw std::runtime_error("malformed event row");}
      const std::int64_t stamp_ns = std::stoll(fields[0]);
      const int index = vehicle_index(fields[1]);
      if (index < 0 || stamp_ns <= 0) {continue;}
      const std::string & kind = fields[2];
      const double a = std::stod(fields[3]), b = std::stod(fields[4]);
      const double c = std::stod(fields[5]), d = std::stod(fields[6]);
      const double e = std::stod(fields[7]), f = std::stod(fields[8]);
      Robot & robot = robots[index];
      ++records;
      if (kind == "velocity") {
        robot.velocity = std::clamp(std::hypot(a, b), 0.0, 5.0);
        if (robot.velocity > 0.2) {robot.velocity_yaw = std::atan2(b, a);}
        if (robot.initialized) {
          robot.local.pf.blend_velocity_observation(robot.velocity, 0.2);
          robot.local.ekf.blend_velocity_observation(robot.velocity, 0.2);
          robot.cooperative.pf.blend_velocity_observation(robot.velocity, 0.2);
          robot.cooperative.ekf.blend_velocity_observation(robot.velocity, 0.2);
        }
      } else if (kind == "imu") {
        const double qnorm = std::hypot(std::hypot(c, d), std::hypot(e, f));
        if (qnorm > 0.5 && qnorm < 1.5) {
          robot.imu_yaw = std::atan2(2 * (f * e + c * d),
            1 - 2 * (d * d + e * e));
          robot.has_imu_yaw = true;
        }
        if (robot.last_imu_ns > 0 && robot.initialized) {
          const double dt = (stamp_ns - robot.last_imu_ns) * 1e-9;
          if (dt > 0.0 && dt <= 0.20) {
            predict(robot.local, dt, a, b);
            predict(robot.cooperative, dt, a, b);
          }
        }
        robot.last_imu_ns = stamp_ns;
        if (robot.initialized) {
          robot.last_local_ns = stamp_ns;
          const std::int64_t slot = stamp_ns / 100'000'000;
          if (slot > robot.last_output_slot) {
            robot.last_output_slot = slot;
            publish_robot(output, stamp_ns, index, robot);
          }
        }
      } else if (kind == "gnss") {
        const std::int64_t second = stamp_ns / 1'000'000'000;
        if (second <= robot.last_gnss_second) {continue;}
        robot.last_gnss_second = second;
        const double x = a + noise(generator);
        const double y = b + noise(generator);
        gnss_output << stamp_ns << ",veh" << index + 1 << ',' << a << ',' << b
                    << ',' << x << ',' << y << '\n';
        ++gnss_samples;
        if (!robot.initialized) {
          const double yaw = robot.velocity > 0.2 ? robot.velocity_yaw :
            (robot.has_imu_yaw ? robot.imu_yaw : 0.0);
          initialize(robot.local, x, y, yaw, robot.velocity);
          initialize(robot.cooperative, x, y, yaw, robot.velocity);
          robot.initialized = true;
        } else {
          update_gnss(robot.local, x, y);
          update_gnss(robot.cooperative, x, y);
        }
      } else if (kind == "uwb" && robot.initialized) {
        if (static_cast<int>(std::lround(a)) != node_ids[index]) {continue;}
        const std::array<std::pair<int, double>, 2> peers{{
          {static_cast<int>(std::lround(b)), c},
          {static_cast<int>(std::lround(d)), e}}};
        for (const auto & [peer_id, range] : peers) {
          const auto found = std::find(node_ids.begin(), node_ids.end(), peer_id);
          if (found == node_ids.end()) {continue;}
          const int peer_index = static_cast<int>(found - node_ids.begin());
          if (peer_index == index || !robots[peer_index].initialized ||
            !std::isfinite(range) || range <= 0.0 || range > 500.0 ||
            std::abs(stamp_ns - robots[peer_index].last_local_ns) > 250'000'000)
          {
            continue;
          }
          const std::int64_t slot = stamp_ns / 200'000'000;
          if (slot <= robot.last_uwb_slot[peer_index]) {continue;}
          robot.last_uwb_slot[peer_index] = slot;
          update_range(robot, robots[peer_index], range);
        }
      }
    }
    for (int i = 0; i < 3; ++i) {
      if (!robots[i].initialized) {throw std::runtime_error("one robot has no GNSS initialization");}
    }
    std::cout << "records=" << records << " gnss_samples=" << gnss_samples;
    for (int i = 0; i < 3; ++i) {
      std::cout << " veh" << i + 1 << "_uwb=" << robots[i].accepted_uwb;
    }
    std::cout << '\n';
  } catch (const std::exception & error) {
    std::cerr << "S3E replay failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
