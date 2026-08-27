#include <cmath>
#include <gtest/gtest.h>
#include "veh_model_description/ackermann_math.hpp"

TEST(AckermannMath, ConvertsSpeedAndSteeringAngle)
{
  EXPECT_NEAR(veh_model_description::steering_to_yaw_rate(0.5, 0.2, 0.4), 0.2534, 1e-3);
}

TEST(AckermannMath, PreservesSteeringSign)
{
  EXPECT_LT(veh_model_description::steering_to_yaw_rate(0.5, -0.2, 0.4), 0.0);
}

TEST(AckermannMath, ClampsSteeringAngle)
{
  EXPECT_NEAR(
    veh_model_description::steering_to_yaw_rate(0.5, 1.0, 0.4),
    0.5 * std::tan(0.5236) / 0.4, 1e-6);
}

TEST(AckermannMath, ZeroSpeedProducesZeroYawRate)
{
  EXPECT_DOUBLE_EQ(veh_model_description::steering_to_yaw_rate(0.0, 0.2, 0.4), 0.0);
}

TEST(AckermannMath, NonFiniteInputProducesZeroYawRate)
{
  EXPECT_DOUBLE_EQ(
    veh_model_description::steering_to_yaw_rate(NAN, 0.2, 0.4), 0.0);
  EXPECT_DOUBLE_EQ(
    veh_model_description::steering_to_yaw_rate(0.5, INFINITY, 0.4), 0.0);
}
