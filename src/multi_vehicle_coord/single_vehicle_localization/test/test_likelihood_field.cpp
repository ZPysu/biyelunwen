#include <vector>

#include <gtest/gtest.h>

#include "single_vehicle_localization/likelihood_field.hpp"

using single_vehicle_localization::LikelihoodField;

TEST(LikelihoodField, DistanceIsZeroAtObstacleAndIncreasesAway)
{
  LikelihoodField field;
  std::vector<int8_t> map(25, 0);
  map[2 * 5 + 2] = 100;
  ASSERT_TRUE(field.set_map(5, 5, 1.0, 0.0, 0.0, map, 2.0));
  EXPECT_NEAR(field.distance_at(2.5, 2.5), 0.0, 1e-9);
  EXPECT_GT(field.distance_at(1.5, 2.5), field.distance_at(2.5, 2.5));
}

TEST(LikelihoodField, MatchingEndpointHasHigherLikelihood)
{
  LikelihoodField field;
  std::vector<int8_t> map(25, 0);
  map[2 * 5 + 2] = 100;
  ASSERT_TRUE(field.set_map(5, 5, 1.0, 0.0, 0.0, map, 2.0));
  const double matching = field.beam_log_likelihood(2.5, 2.5, 10.0, 0.2, 0.9, 0.1);
  const double distant = field.beam_log_likelihood(0.5, 0.5, 10.0, 0.2, 0.9, 0.1);
  EXPECT_GT(matching, distant);
}

TEST(LikelihoodField, OutsideMapReceivesMinimumLikelihood)
{
  LikelihoodField field;
  std::vector<int8_t> map(25, 0);
  map[2 * 5 + 2] = 100;
  ASSERT_TRUE(field.set_map(5, 5, 1.0, 0.0, 0.0, map, 2.0));
  EXPECT_LT(field.beam_log_likelihood(-1.0, -1.0, 10.0, 0.2, 0.9, 0.1), -10.0);
}
