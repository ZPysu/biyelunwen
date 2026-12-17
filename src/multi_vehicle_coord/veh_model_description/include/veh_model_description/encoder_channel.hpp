#pragma once
#include <cmath>
#include <cstdint>
#include "veh_model_description/profile.hpp"

namespace veh_model_description::encoder_model
{
namespace cfg = inspection_vehicle::encoder;
constexpr double turn = 6.283185307179586;
constexpr double cpr = cfg::output_counts > 0 ? cfg::output_counts :
  cfg::motor_lines * cfg::quadrature * cfg::reduction;
constexpr int64_t period = static_cast<int64_t>(cfg::sample_ms * 1000000);
static_assert(period >= 1000000 && period <= 50000000, "encoder sample period: 1..50 ms");
static_assert(cfg::publish_every == static_cast<int>(cfg::publish_every) &&
  cfg::publish_every * period <= 50000000, "encoder publish interval must be <=50 ms");
static_assert(cfg::output_counts > 0 || (cfg::quadrature == 1 || cfg::quadrature == 2 ||
  cfg::quadrature == 4), "invalid AB decode mode");
static_assert(cpr >= 1 && cpr * inspection_vehicle::physical::wheel_rate *
  (period + 1000000) / 1e9 / turn < 32767, "ambiguous 16-bit encoder difference");

// 模拟 AB 相边沿累计。保留不足一计数的相位，反向越过同一边沿会抵消先前计数。
struct Channel
{
  double angle = 0;
  double phase = 0.5;  // 初始位于一个计数区间的中央
  uint16_t timer = 0, sampled = 0;
  int64_t total = 0;

  void advance(double current)
  {
    // 每个物理步解开关节角回绕，兼容连续角和主值角。
    phase += std::remainder(current - angle, turn) * cpr / turn;
    angle = current;
    const auto edges = static_cast<int64_t>(std::floor(phase));
    phase -= edges;
    timer = static_cast<uint16_t>(timer + edges);
  }

  void sample()
  {
    // 窄计数器按模差扩展，负方向跨零不产生正向尖峰。
    const uint16_t d = static_cast<uint16_t>(timer - sampled);
    total += d < 32768 ? static_cast<int>(d) : static_cast<int>(d) - 65536;
    sampled = timer;
  }
};

}  // namespace veh_model_description::encoder_model
