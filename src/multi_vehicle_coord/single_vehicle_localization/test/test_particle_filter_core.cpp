#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "single_vehicle_localization/particle_filter_core.hpp"

using single_vehicle_localization::Particle;
using single_vehicle_localization::ParticleFilterCore;

TEST(ParticleFilterCore, PredictsAckermannMotion)
{
  ParticleFilterCore filter(1, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 1.0, 1.0}});
  filter.predict(0.1, 0.0, 0.0, 0.4, 0.0, 0.0);
  EXPECT_NEAR(filter.particles().front().x, 0.1, 1e-9);
}

TEST(ParticleFilterCore, UsesGpsAntennaLeverArm)
{
  ParticleFilterCore filter(2, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 0.0, 0.5}, Particle{1.0, 0.0, 0.0, 0.0, 0.5}});
  filter.update_gps(0.15, 0.0, 0.05, 0.15);
  EXPECT_GT(filter.particles()[0].weight, filter.particles()[1].weight);
}

TEST(ParticleFilterCore, AppliesLidarLogLikelihood)
{
  ParticleFilterCore filter(2, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 0.0, 0.5}, Particle{1.0, 0.0, 0.0, 0.0, 0.5}});
  filter.apply_log_likelihood({0.0, -10.0});
  EXPECT_GT(filter.particles()[0].weight, filter.particles()[1].weight);
}

TEST(ParticleFilterCore, ComputesEffectiveSampleSize)
{
  ParticleFilterCore filter(2, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 0.0, 0.5}, Particle{0.0, 0.0, 0.0, 0.0, 0.5}});
  EXPECT_NEAR(filter.effective_sample_size(), 2.0, 1e-9);
}

TEST(ParticleFilterCore, LowVarianceResamplingRestoresUniformWeights)
{
  ParticleFilterCore filter(3, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 0.0, 0.98}, Particle{1.0, 0.0, 0.0, 0.0, 0.01}, Particle{2.0, 0.0, 0.0, 0.0, 0.01}});
  filter.low_variance_resample();
  for (const auto & particle : filter.particles()) {EXPECT_NEAR(particle.weight, 1.0 / 3.0, 1e-9);}
}

TEST(ParticleFilterCore, RejectsInvalidPredictionTime)
{
  ParticleFilterCore filter(1, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 1.0, 1.0}});
  filter.predict(1.0, 0.0, 0.3, 0.4, 0.0, 0.0);
  EXPECT_NEAR(filter.particles().front().x, 0.0, 1e-9);
}
