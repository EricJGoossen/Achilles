// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A motor's shaft: one body on a joint that only yaws, with an actuator and
// a rate sensor on it, for the actuator tests.

#pragma once

#include <cstdint>
#include <string>

#include "interface/simulation.hpp"
#include "sensing_scene.hpp"
#include "temp_dir.hpp"

namespace achilles::test_support {

// A dc_motor's settings, as LoadShaft's `settings`: Kt = Ke = 0.3, 0.2 ohm,
// 24 V, 20 A; 10:1 down (gear ratio 0.1), 90% efficient.
inline const std::string kShaftMotor =
    "  torque_constant: 0.3\n  back_emf_constant: 0.3\n"
    "  resistance: 0.2\n  bus_voltage: 24\n  max_current: 20\n"
    "  gear_ratio: 0.1\n  gearbox_efficiency: 0.9\n";

// kShaftMotor's effort at the joint for 1 A at stall: 0.3 * 0.9 / 0.1.
inline constexpr float kShaftMotorOneAmpStall = 2.7F;

// One body (1 kg, 0.1 kg m^2 about each axis) on a joint that only yaws --
// a motor's shaft, for the actuator model tests -- with a joint_velocity
// truth sensor and a yaw actuator (shaft_motor) of `kind` on it, loaded and
// initialized with `seed`. `settings` is the rest of its config: block, each
// line indented and newline-terminated. Throws whatever Simulation's load or
// Init throws.
inline void LoadShaft(
    const TempDir& dir,
    interface::Simulation& sim,
    const std::string& kind,
    const std::string& settings,
    std::uint64_t seed = 1
) {
  dir.Write(
      "shaft_rate.arow",
      SensorFile("shaft_rate", "joint_velocity", "rig", "shaft")
  );
  dir.Write(
      "shaft_motor.arow",
      "actuator: shaft_motor\nkind: " + kind +
          "\nattach: {archetype: rig, joint: shaft}\n"
          "config:\n  axis: [0, 0, 1]\n" +
          settings
  );
  const auto file = dir.Write(
      "rig.arow",
      Archetype(
          "rig",
          {SceneJoint{.name = "shaft", .dof = 2}},
          {"shaft_rate.arow", "shaft_motor.arow"}
      )
  );
  sim.LoadArowFile(file.string());
  sim.Init(seed);
}

// The shaft's rate, from its truth sensor.
inline float ShaftRate(const interface::Simulation& sim) {
  return sim.Sensor<interface::truth::JointVelocity>("shaft_rate")
      .Read()
      .value[0];
}

}  // namespace achilles::test_support
