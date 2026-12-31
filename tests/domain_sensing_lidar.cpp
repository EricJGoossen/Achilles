// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Lidars read through a real Simulation, over the ground: ranges, misses,
// error and noise.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "domain/sensing/lidar.hpp"
#include "interface/simulation.hpp"
#include "support/sensing_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::sensing::Lidar;
using achilles::interface::Simulation;
using achilles::test_support::Archetype;
using achilles::test_support::kZUpConfig;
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

// A single-beam lidar 1 m over the ground looking down, one looking up at
// nothing, and a noisy one looking down; and two looking down that ignore a
// collision group: the ground's (group 1), or one nothing is in.
class LidarOverGround : public ::testing::Test {
 protected:
  void Build(Simulation& sim, std::uint64_t seed) {
    SceneJoint world{.name = "world"};
    SceneJoint ground{
        .name = "ground",
        .parent = "world",
        .translation = {0, 0, -0.1F},
        .extents = {2, 2, 0.1F},
        .group = 1
    };
    SceneJoint post{
        .name = "post", .parent = "world", .translation = {0, 0, 1.0F}
    };
    dir_.Write(
        "scene.arow",
        Archetype(
            "scene",
            {world, ground, post},
            {"down.arow",
             "up.arow",
             "noisy.arow",
             "coarse.arow",
             "blind.arow",
             "other.arow"}
        )
    );
    // Sensor +x onto the body's -z (down) or +z (up): a quarter turn about
    // y either way.
    const std::string down =
        "mount: {translation: [0, 0, 0], rotation: [0.70710678, 0, "
        "0.70710678, 0]}";
    const std::string up =
        "mount: {translation: [0, 0, 0], rotation: [0.70710678, 0, "
        "-0.70710678, 0]}";
    const std::string one_beam = "horizontal_samples: 1";
    const std::string narrow = "horizontal_fov: 0.01";
    dir_.Write(
        "down.arow",
        SensorFile("down", "lidar", "scene", "post", {down, one_beam, narrow})
    );
    dir_.Write(
        "up.arow",
        SensorFile("up", "lidar", "scene", "post", {up, one_beam, narrow})
    );
    dir_.Write(
        "noisy.arow",
        SensorFile(
            "noisy",
            "lidar",
            "scene",
            "post",
            {down, one_beam, narrow, "range_noise: 0.05"}
        )
    );
    dir_.Write(
        "coarse.arow",
        SensorFile(
            "coarse",
            "lidar",
            "scene",
            "post",
            {down, one_beam, narrow, "range_bias: 0.06", "resolution: 0.25"}
        )
    );
    dir_.Write(
        "blind.arow",
        SensorFile(
            "blind",
            "lidar",
            "scene",
            "post",
            {down, one_beam, narrow, "ignore_groups: 1"}
        )
    );
    dir_.Write(
        "other.arow",
        SensorFile(
            "other",
            "lidar",
            "scene",
            "post",
            {down, one_beam, narrow, "ignore_groups: 2"}
        )
    );
    dir_.Write("config.yaml", kZUpConfig);
    sim.LoadArowFile((dir_.Path() / "scene.arow").string());
    sim.LoadConfigFile((dir_.Path() / "config.yaml").string());
    sim.Init(seed);
    Steps(sim, 2);
  }

  float Range(const Simulation& sim, const std::string& name) {
    const auto scan = sim.Sensor<Lidar>(name).Read();
    EXPECT_EQ(scan.value.beams, 1U);
    return scan.value.ranges[0];
  }

  TempDir dir_;
};

}  // namespace

// A beam's range is the distance to the surface it hits.
TEST_F(LidarOverGround, ABeamReadsTheDistanceToWhatItHits) {
  Simulation sim;
  Build(sim, 1);
  EXPECT_NEAR(Range(sim, "down"), 1.0F, 1e-3F);
}

// A body in a group the lidar ignores isn't seen; one in any other group is.
TEST_F(LidarOverGround, ABodyInAnIgnoredGroupIsntSeen) {
  Simulation sim;
  Build(sim, 1);
  EXPECT_TRUE(std::isinf(Range(sim, "blind")));
  EXPECT_NEAR(Range(sim, "other"), 1.0F, 1e-3F);
}

// A miss reads infinity, never a made-up range.
TEST_F(LidarOverGround, ABeamThatHitsNothingReadsInfinity) {
  Simulation sim;
  Build(sim, 1);
  EXPECT_TRUE(std::isinf(Range(sim, "up")));
}

// The range error model is applied to every beam's range.
TEST_F(LidarOverGround, BiasAndResolutionApplyToTheRange) {
  Simulation sim;
  Build(sim, 1);
  // 1 + 0.06, to the nearest 0.25.
  EXPECT_FLOAT_EQ(Range(sim, "coarse"), 1.0F);
}

// Noise repeats with the seed and changes with it.
TEST_F(LidarOverGround, NoiseIsTheSameForTheSameSeedAndDiffersForAnother) {
  Simulation first;
  Build(first, 7);
  Simulation again;
  Build(again, 7);
  Simulation other;
  Build(other, 8);
  const float noisy = Range(first, "noisy");
  EXPECT_NE(noisy, 1.0F);
  EXPECT_NEAR(noisy, 1.0F, 0.3F);
  EXPECT_EQ(noisy, Range(again, "noisy"));
  EXPECT_NE(noisy, Range(other, "noisy"));
}
