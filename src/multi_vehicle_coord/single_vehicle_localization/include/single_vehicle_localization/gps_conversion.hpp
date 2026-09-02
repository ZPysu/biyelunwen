#ifndef SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_
#define SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_

#include <cmath>

namespace single_vehicle_localization
{

struct LocalPoint
{
  double x{0.0};
  double y{0.0};
  bool valid{false};
};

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
  constexpr double earth_radius = 6378137.0;
  constexpr double degrees_to_radians = M_PI / 180.0;
  const double latitude_reference = latitude_reference_deg * degrees_to_radians;
  const double east = earth_radius * std::cos(latitude_reference) *
    (longitude_deg - longitude_reference_deg) * degrees_to_radians;
  const double north = earth_radius *
    (latitude_deg - latitude_reference_deg) * degrees_to_radians;
  const double yaw = enu_to_map_yaw_deg * degrees_to_radians;
  return {
    std::cos(yaw) * east - std::sin(yaw) * north,
    std::sin(yaw) * east + std::cos(yaw) * north,
    true};
}

}  // namespace single_vehicle_localization

#endif  // SINGLE_VEHICLE_LOCALIZATION__GPS_CONVERSION_HPP_
