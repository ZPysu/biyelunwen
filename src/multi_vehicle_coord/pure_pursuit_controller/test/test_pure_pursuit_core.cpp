#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "pure_pursuit_controller/pure_pursuit_core.hpp"

using pure_pursuit_controller::Point2D;
using pure_pursuit_controller::PursuitParameters;

TEST(PurePursuitCore, ScalesAndClampsLookaheadDistance)
{
  PursuitParameters parameters;
  EXPECT_DOUBLE_EQ(
    pure_pursuit_controller::lookahead_distance(0.0, parameters), 0.3);
  EXPECT_DOUBLE_EQ(
    pure_pursuit_controller::lookahead_distance(0.5, parameters), 0.6);
  EXPECT_DOUBLE_EQ(
    pure_pursuit_controller::lookahead_distance(10.0, parameters), 0.9);
}

TEST(PurePursuitCore, PreservesSteeringSignAndClampsMagnitude)
{
  PursuitParameters parameters;
  const double left = pure_pursuit_controller::steering_angle(0.6, 0.2, parameters);
  const double right = pure_pursuit_controller::steering_angle(0.6, -0.2, parameters);
  const double saturated = pure_pursuit_controller::steering_angle(0.01, 1.0, parameters);
  EXPECT_GT(left, 0.0);
  EXPECT_LT(right, 0.0);
  EXPECT_NEAR(left, -right, 1e-12);
  EXPECT_DOUBLE_EQ(saturated, parameters.max_steer);
}

TEST(PurePursuitCore, ConvertsInvalidTargetsToSafeZero)
{
  PursuitParameters parameters;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(pure_pursuit_controller::steering_angle(nan, 0.2, parameters), 0.0);
  EXPECT_DOUBLE_EQ(pure_pursuit_controller::steering_angle(0.0, 0.0, parameters), 0.0);
  EXPECT_DOUBLE_EQ(pure_pursuit_controller::approach_speed(nan, parameters), 0.0);
}

TEST(PurePursuitCore, SlowsAndStopsNearGoal)
{
  PursuitParameters parameters;
  EXPECT_DOUBLE_EQ(pure_pursuit_controller::approach_speed(1.0, parameters), 0.5);
  EXPECT_NEAR(pure_pursuit_controller::approach_speed(0.3, parameters), 0.25, 1e-12);
  EXPECT_DOUBLE_EQ(pure_pursuit_controller::approach_speed(0.15, parameters), 0.0);
}

TEST(PurePursuitCore, PrunesToNearestPointAndInterpolatesLookahead)
{
  const std::vector<Point2D> path{
    {-0.4, 0.0}, {-0.1, 0.0}, {0.2, 0.0}, {0.8, 0.0}};
  const auto nearest = pure_pursuit_controller::nearest_point_index(path, 0);
  ASSERT_EQ(nearest, 1U);

  Point2D target;
  ASSERT_TRUE(pure_pursuit_controller::interpolate_lookahead(
      path, nearest, 0.6, target));
  EXPECT_NEAR(target.x, 0.6, 1e-12);
  EXPECT_NEAR(target.y, 0.0, 1e-12);
}

TEST(PurePursuitCore, RejectsMissingOrNonFinitePath)
{
  Point2D target;
  EXPECT_FALSE(pure_pursuit_controller::interpolate_lookahead({}, 0, 0.6, target));
  const std::vector<Point2D> invalid{
    {0.0, 0.0}, {std::numeric_limits<double>::infinity(), 0.0}};
  EXPECT_FALSE(pure_pursuit_controller::interpolate_lookahead(
      invalid, 0, 0.6, target));
}
