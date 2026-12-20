#ifndef SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_

// ============================================================================
// 文件：gps_conversion.hpp
// 功能：北斗/GPS 经纬度 → 局部平面坐标（map 系）转换。
//
// 算法：局部等距圆柱投影（equirectangular approximation）。
// 在参考纬度 phi0 附近，小范围内经纬度差可线性化为平面位移：
//   east  = R * cos(phi0) * dlon * (pi/180)
//   north = R * dlat * (pi/180)
// 其中 R = 6378137.0 m（WGS-84 椭球长半轴），phi0 为参考纬度。
// 该近似在数公里范围内误差可忽略，满足园区级定位需求。
//
// 再通过旋转角 enu_to_map_yaw 将东北天（ENU）平面坐标旋转到 map 系：
//   map_x = cos(yaw)*east - sin(yaw)*north
//   map_y = sin(yaw)*east + cos(yaw)*north
// ============================================================================

#include <cmath>

namespace single_vehicle_localization
{

/// 局部平面坐标点；valid=false 表示输入非法，调用方应丢弃该观测。
struct LocalPoint
{
  double x{0.0};       ///< map 系 x（m）
  double y{0.0};       ///< map 系 y（m）
  bool valid{false};   ///< 转换是否有效
};

/// 将 GPS 经纬度（度）转换为 map 局部平面坐标（m）。
///
/// @param latitude_deg,longitude_deg             当前 GPS 观测（度）
/// @param latitude_reference_deg,longitude_reference_deg 参考原点（度）
/// @param enu_to_map_yaw_deg                     ENU→map 旋转角（度，逆时针为正）
/// @return 转换结果；任一输入非有限值时返回 valid=false
inline LocalPoint gps_to_map(
  double latitude_deg, double longitude_deg,
  double latitude_reference_deg, double longitude_reference_deg,
  double enu_to_map_yaw_deg)
{
  if (!std::isfinite(latitude_deg) || !std::isfinite(longitude_deg) ||
    !std::isfinite(latitude_reference_deg) || !std::isfinite(longitude_reference_deg) ||
    !std::isfinite(enu_to_map_yaw_deg))
  {
    return {};
  }
  // WGS-84 长半轴与角度→弧度常量
  constexpr double earth_radius = 6378137.0;
  constexpr double degrees_to_radians = M_PI / 180.0;
  const double latitude_reference = latitude_reference_deg * degrees_to_radians;
  // 等距圆柱投影：东向按参考纬度余弦缩放，北向直接线性
  const double east = earth_radius * std::cos(latitude_reference) *
    (longitude_deg - longitude_reference_deg) * degrees_to_radians;
  const double north = earth_radius *
    (latitude_deg - latitude_reference_deg) * degrees_to_radians;
  // ENU（东北）→ map 系的二维旋转
  const double yaw = enu_to_map_yaw_deg * degrees_to_radians;
  return {
    std::cos(yaw) * east - std::sin(yaw) * north,
    std::sin(yaw) * east + std::cos(yaw) * north,
    true};
}

}  // namespace single_vehicle_localization

#endif  // SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_