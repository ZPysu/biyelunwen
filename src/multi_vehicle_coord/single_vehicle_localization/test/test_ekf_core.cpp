#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include <limits>
#include "single_vehicle_localization/ekf_core.hpp"
#include "single_vehicle_localization/particle_filter_core.hpp"
using single_vehicle_localization::EkfCore;
using single_vehicle_localization::ParticleFilterCore;

TEST(EkfCore, DeterministicPredictionMatchesParticleModel)
{
  EkfCore ekf;
  ParticleFilterCore pf(1, 42);
  ekf.initialize(1, 2, 0.3, 1, 0, 0, 0);
  pf.initialize(1, 2, 0.3, 1, 0, 0, 0);
  for (int i = 0; i < 100; ++i) {
    ekf.predict(0.01, 0.2, 0.1, 0.4, 0, 0);
    pf.predict(0.01, 0.2, 0.1, 0.4, 0, 0);
  }
  EXPECT_NEAR(ekf.estimate().x, pf.estimate().x, 1e-12);
  EXPECT_NEAR(ekf.estimate().y, pf.estimate().y, 1e-12);
  EXPECT_NEAR(ekf.estimate().yaw, pf.estimate().yaw, 1e-12);
  EXPECT_NEAR(ekf.estimate().velocity, pf.estimate().velocity, 1e-12);
}
TEST(EkfCore, GpsUpdateHasAnalyticKalmanResult)
{
  EkfCore ekf;
  ekf.initialize(0, 0, 0, 0, 2, 0, 0);
  ekf.update_gps(10, -5, 1, 0);
  EXPECT_NEAR(ekf.estimate().x, 8, 1e-12);
  EXPECT_NEAR(ekf.estimate().y, -4, 1e-12);
  EXPECT_NEAR(ekf.covariance()(0, 0), 0.8, 1e-12);
}
TEST(EkfCore, AntennaPositionDoesNotMoveVehicleWhenResidualIsZero)
{
  EkfCore ekf;
  ekf.initialize(1, 2, M_PI/2, 0, 1, 0.2, 0.1);
  ekf.update_gps(1, 2.15, 0.5, 0.15);
  EXPECT_NEAR(ekf.estimate().x, 1, 1e-12);
  EXPECT_NEAR(ekf.estimate().y, 2, 1e-12);
}
TEST(EkfCore, CovarianceStaysSymmetricPositiveSemidefinite)
{
  EkfCore ekf;
  ekf.initialize(0, 0, 3.14, 0.5, 1, 0.1, 0.1);
  for (int i = 0; i < 300; ++i) {
    ekf.predict(0.01, 0, 0.1, 0.4, 0.1, 0.02);
    ekf.blend_velocity_observation(0.5, 0.2);
    ekf.update_gps(0, 0, 2, 0.15);
    EXPECT_TRUE(ekf.covariance().allFinite());
    EXPECT_LT((ekf.covariance()-ekf.covariance().transpose()).norm(), 1e-12);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(ekf.covariance());
    EXPECT_GE(solver.eigenvalues().minCoeff(), -1e-12);
    EXPECT_LT(ekf.estimate().yaw, M_PI);
    EXPECT_GE(ekf.estimate().yaw, -M_PI);
  }
}
TEST(EkfCore, RejectsInvalidInputWithoutChangingState)
{
  EkfCore ekf;
  ekf.initialize(1, 2, 0, 1, 1, 0.1, 0.1);
  auto before = ekf.covariance();
  auto nan = std::numeric_limits<double>::quiet_NaN();
  ekf.predict(-0.1, 0, 0, 0.4, 0.1, 0.02);
  ekf.predict(0.3, 0, 0, 0.4, 0.1, 0.02);
  ekf.predict(0.01, nan, 0, 0.4, 0.1, 0.02);
  ekf.update_gps(nan, 0, 1, 0.15);
  EXPECT_EQ(ekf.estimate().x, 1);
  EXPECT_EQ(ekf.covariance(), before);
}
