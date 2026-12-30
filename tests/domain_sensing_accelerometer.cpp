// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Accelerometers read through a real Simulation: on a body spinning at a
// known rate (support/spinner_scene.hpp), and on a box falling onto the
// ground and coming to rest (the contact solver's constrained acceleration).
#include <gtest/gtest.h>

#include "domain/sensing/accelerometer.hpp"
#include "interface/simulation.hpp"
#include "support/sensing_scene.hpp"
#include "support/spinner_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::sensing::Accelerometer;
using achilles::interface::Simulation;
using achilles::test_support::Archetype;
using achilles::test_support::kGravity;
using achilles::test_support::kLever;
using achilles::test_support::kSpin;
using achilles::test_support::kZUpConfig;
using achilles::test_support::LoadSpinner;
using achilles::test_support::SceneJoint;
using achilles::test_support::SensorFile;
using achilles::test_support::TempDir;

namespace {

constexpr float kDt = 0.002F;

void Steps(Simulation& sim, int count) {
  for (int i = 0; i < count; ++i) {
    sim.Step(kDt);
  }
}

// The spinning body of support/spinner_scene.hpp, loaded.
class Spinner : public ::testing::Test {
 protected:
  void SetUp() override { LoadSpinner(dir_, sim_); }

  TempDir dir_;
  Simulation sim_;
};

// A box dropped onto the ground: free-fall reads nothing, resting reads
// the ground's support -- the contact solver's constrained acceleration.
class DroppedBox : public ::testing::Test {
 protected:
  void SetUp() override {
    SceneJoint world{.name = "world"};
    SceneJoint ground{
        .name = "ground",
        .parent = "world",
        .translation = {0, 0, -0.1F},
        .extents = {2, 2, 0.1F},
        .group = 1,
        .mask = 2
    };
    SceneJoint box{
        .name = "box",
        .parent = "world",
        .dof = 6,
        .translation = {0, 0, 0.6F},
        .extents = {0.1F, 0.1F, 0.1F},
        .group = 2,
        .mask = 1
    };
    dir_.Write(
        "scene.arow", Archetype("scene", {world, ground, box}, {"accel.arow"})
    );
    dir_.Write(
        "accel.arow", SensorFile("accel", "accelerometer", "scene", "box")
    );
    dir_.Write("config.yaml", kZUpConfig);
    sim_.LoadArowFile((dir_.Path() / "scene.arow").string());
    sim_.LoadConfigFile((dir_.Path() / "config.yaml").string());
    sim_.Init(1);
    sim_.SetIntegrator(Simulation::Integrator::kSemiImplicitEuler);
  }

  TempDir dir_;
  Simulation sim_;
};

}  // namespace

// Off the axis, specific force is the centripetal pull toward the axis
// plus the support against gravity: (-w^2 r, 0, g) in the body's axes.
TEST_F(Spinner, AnAccelerometerOffTheAxisReadsCentripetalPlusSupport) {
  Steps(sim_, 100);
  const auto reading = sim_.Sensor<Accelerometer>("accel").Read();
  EXPECT_NEAR(reading.value.X(), -kSpin * kSpin * kLever, 1e-3F);
  EXPECT_NEAR(reading.value.Y(), 0.0F, 1e-3F);
  EXPECT_NEAR(reading.value.Z(), kGravity, 1e-3F);
}

// It reads specific force: zero falling, gravity's reaction at rest.
TEST_F(DroppedBox, AnAccelerometerReadsNothingInFreeFallAndGravityAtRest) {
  Steps(sim_, 50);  // 0.1 s: still falling
  const auto handle = sim_.Sensor<Accelerometer>("accel");
  EXPECT_NEAR(handle.Read().value.Norm(), 0.0F, 1e-3F);

  Steps(sim_, 1500);  // 3 s: landed and settled
  const auto resting = handle.Read().value;
  EXPECT_NEAR(resting.Z(), kGravity, 0.05F);
  EXPECT_NEAR(resting.X(), 0.0F, 0.05F);
  EXPECT_NEAR(resting.Y(), 0.0F, 0.05F);
}
