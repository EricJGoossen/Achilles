// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Three copies of a one-joint arm, each carrying a gyroscope: the scene the
// handle, attachment-list and simulation tests find sensors in.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "interface/simulation.hpp"
#include "sensing_scene.hpp"
#include "temp_dir.hpp"

namespace achilles::test_support {

// How many copies of the arm the world holds.
inline constexpr std::size_t kArmCopies = 3;

// Writes a world with kArmCopies copies of a one-joint arm (yawing at
// 1 rad/s about its own +z), each with a gyroscope "gyro" configured by
// `gyro_config`, and `extra_includes` -- files the test writes itself --
// on the arm too. Gravity is along -z.
inline void WriteArms(
    const TempDir& dir,
    const std::vector<std::string>& gyro_config = {},
    const std::vector<std::string>& extra_includes = {}
) {
  SceneJoint world{.name = "world"};
  dir.Write("world.arow", Archetype("world", {world}, {"arm.arow"}));
  std::vector<std::string> includes = {"gyro.arow"};
  includes.insert(includes.end(), extra_includes.begin(), extra_includes.end());
  const std::string arm = Archetype(
      "arm",
      {SceneJoint{.name = "link", .dof = 2, .velocity = {1.0F, 0, 0, 0, 0, 0}}},
      includes,
      "world",
      "world"
  );
  dir.Write("arm.arow", "copies: " + std::to_string(kArmCopies) + "\n" + arm);
  dir.Write(
      "gyro.arow", SensorFile("gyro", "gyroscope", "arm", "link", gyro_config)
  );
  dir.Write("config.yaml", kZUpConfig);
}

// Loads what WriteArms wrote into `sim` and initializes it with `seed`.
// Throws whatever Simulation's load or Init throws.
inline void LoadArms(
    const TempDir& dir, interface::Simulation& sim, std::uint64_t seed = 1
) {
  sim.LoadArowFile((dir.Path() / "world.arow").string());
  sim.LoadConfigFile((dir.Path() / "config.yaml").string());
  sim.Init(seed);
}

}  // namespace achilles::test_support
