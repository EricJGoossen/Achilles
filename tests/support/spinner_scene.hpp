// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A body spinning freely about the world's vertical, carrying one of each
// sensor kind whose answer that motion gives in closed form: the scene the
// sensor kind tests read.

#pragma once

#include <string>

#include "interface/simulation.hpp"
#include "sensing_scene.hpp"
#include "temp_dir.hpp"

namespace achilles::test_support {

inline constexpr float kSpin = 2.0F;   // rad/s about +z
inline constexpr float kLever = 0.5F;  // the accelerometer's offset, m
inline constexpr float kGravity = 9.81F;

// Writes and loads, into `sim`, a body spinning at kSpin about the world's
// +z with nothing slowing it, carrying:
//   - multi, single: encoders about +z, multi-turn and single-turn;
//   - gyro: a gyroscope, and gyro_tilted: one turned a quarter turn about x,
//     so its +y is the body's +z;
//   - accel: an accelerometer kLever along the body's +x;
//   - mag: a magnetometer;
//   - truth: a world_transform truth sensor.
// Gravity is along -z.
inline void LoadSpinner(const TempDir& dir, interface::Simulation& sim) {
  SceneJoint world{.name = "world"};
  SceneJoint spinner{
      .name = "spinner",
      .parent = "world",
      .dof = 2,  // yaw, about +z
      .velocity = {kSpin, 0, 0, 0, 0, 0}
  };
  dir.Write(
      "scene.arow",
      Archetype(
          "scene",
          {world, spinner},
          {"multi.arow",
           "single.arow",
           "gyro.arow",
           "gyro_tilted.arow",
           "accel.arow",
           "mag.arow",
           "truth.arow"}
      )
  );
  dir.Write(
      "multi.arow",
      SensorFile("multi", "encoder", "scene", "spinner", {"axis: [0, 0, 1]"})
  );
  dir.Write(
      "single.arow",
      SensorFile(
          "single",
          "encoder",
          "scene",
          "spinner",
          {"axis: [0, 0, 1]", "multi_turn: false"}
      )
  );
  dir.Write("gyro.arow", SensorFile("gyro", "gyroscope", "scene", "spinner"));
  dir.Write(
      "gyro_tilted.arow",
      SensorFile(
          "gyro_tilted",
          "gyroscope",
          "scene",
          "spinner",
          {"mount: {translation: [0, 0, 0], rotation: [0.70710678, "
           "0.70710678, 0, 0]}"}
      )
  );
  dir.Write(
      "accel.arow",
      SensorFile(
          "accel",
          "accelerometer",
          "scene",
          "spinner",
          {"mount: {translation: [" + std::to_string(kLever) +
           ", 0, 0], rotation: [1, 0, 0, 0]}"}
      )
  );
  dir.Write("mag.arow", SensorFile("mag", "magnetometer", "scene", "spinner"));
  dir.Write(
      "truth.arow", SensorFile("truth", "world_transform", "scene", "spinner")
  );
  dir.Write("config.yaml", kZUpConfig);
  sim.LoadArowFile((dir.Path() / "scene.arow").string());
  sim.LoadConfigFile((dir.Path() / "config.yaml").string());
  sim.Init(1);
}

}  // namespace achilles::test_support
