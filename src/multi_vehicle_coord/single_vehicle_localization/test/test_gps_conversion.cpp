#include <cmath>

#include <gtest/gtest.h>

#include "single_vehicle_localization/gps_conversion.hpp"

using single_vehicle_localization::gps_to_map;

TEST(GpsConversion, ReferencePointMapsToOrigin)
{
  const auto point = gps_to_map(39.9088, 116.3975, 39.9088, 116.3975, 0.0);
  EXPECT_NEAR(point.x, 0.0, 1e-9);
  EXPECT_NEAR(point.y, 0.0, 1e-9);
}

TEST(GpsConversion, RotatesEnuIntoMap)
{
  constexpr double radius = 6378137.0;
  constexpr double radians_to_degrees = 180.0 / M_PI;
  const double longitude = 116.3975 +
    1.0 / (radius * std::cos(39.9088 * M_PI / 180.0)) * radians_to_degrees;
  const auto point = gps_to_map(39.9088, longitude, 39.9088, 116.3975, 90.0);
  EXPECT_NEAR(point.x, 0.0, 1e-6);
  EXPECT_NEAR(point.y, 1.0, 1e-6);
}

TEST(GpsConversion, RejectsNonFiniteInput)
{
  const auto point = gps_to_map(NAN, 116.3975, 39.9088, 116.3975, 0.0);
  EXPECT_FALSE(point.valid);
}
