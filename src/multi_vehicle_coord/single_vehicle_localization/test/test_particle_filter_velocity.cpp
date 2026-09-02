#include <gtest/gtest.h>

#include "single_vehicle_localization/particle_filter_core.hpp"

using single_vehicle_localization::Particle;
using single_vehicle_localization::ParticleFilterCore;

TEST(ParticleFilterCore, BlendsVelocityTowardCommand)
{
  ParticleFilterCore filter(1, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 0.0, 1.0}});
  filter.blend_velocity_observation(0.5, 0.2);
  EXPECT_NEAR(filter.particles().front().velocity, 0.1, 1e-9);
}

TEST(ParticleFilterCore, ClampsInvalidCommandVelocity)
{
  ParticleFilterCore filter(1, 42);
  filter.set_particles({Particle{0.0, 0.0, 0.0, 1.0, 1.0}});
  filter.blend_velocity_observation(10.0, 1.0);
  EXPECT_NEAR(filter.particles().front().velocity, 5.0, 1e-9);
}
