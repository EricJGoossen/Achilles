// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Truth sensors read through a real Simulation: exactly the sim's own
// field, from Init on.
#include <gtest/gtest.h>

#include <cstddef>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/sensing/truth_sensor.hpp"
#include "interface/simulation.hpp"
#include "support/joint_row.hpp"
#include "support/sensing_scene.hpp"
#include "support/spinner_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::aba::ABAField;
using achilles::interface::Simulation;
using achilles::test_support::Archetype;
using achilles::test_support::JointRow;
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

}  // namespace

// A truth sensor's reading is the field's value, bit for bit.
TEST_F(Spinner, ATruthSensorReadsTheFieldExactly) {
  Steps(sim_, 50);
  using Truth = achilles::domain::sensing::truth::WorldTransform;
  const auto reading = sim_.Sensor<Truth>("truth").Read();
  const std::size_t row = JointRow(sim_, {"scene", "spinner"});
  const auto pose = sim_.Context()
                        .ViewFor<ABAAlgorithm>()
                        .Load<ABAField::kWorldTransform, ScalarOperationT>(row);
  EXPECT_EQ(reading.value.Rotation().W(), pose.Rotation().W());
  EXPECT_EQ(reading.value.Rotation().Z(), pose.Rotation().Z());
}

// A truth sensor's first reading is the field's own initial value, before any
// Step: here, a shaft already turning. Its sequence stays 0.
TEST(TruthSensor, IsValidFromInit) {
  TempDir dir;
  dir.Write("rate.arow", SensorFile("rate", "joint_velocity", "rig", "shaft"));
  const auto file = dir.Write(
      "rig.arow",
      Archetype(
          "rig",
          {SceneJoint{.name = "shaft", .dof = 2, .velocity = {3, 0, 0, 0, 0, 0}}
          },
          {"rate.arow"}
      )
  );
  Simulation sim;
  sim.LoadArowFile(file.string());
  sim.Init(1);
  const auto reading =
      sim.Sensor<achilles::interface::truth::JointVelocity>("rate").Read();
  EXPECT_EQ(reading.sequence, 0U);
  EXPECT_FLOAT_EQ(reading.value[0], 3.0F);
}
