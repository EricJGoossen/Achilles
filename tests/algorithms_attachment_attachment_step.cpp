// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::attachment's steps on a real scene: DriveStep puts an
// actuator's effort on the torque half ABA reads next, ReadStep publishes
// every sensor's reading, and InitStep starts them all over.
#include <gtest/gtest.h>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/aba/aba_step.hpp"
#include "algorithms/attachment/attachment_step.hpp"
#include "algorithms/sim_types.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/sim_config.hpp"
#include "interface/simulation.hpp"
#include "support/joint_row.hpp"
#include "support/shaft_scene.hpp"
#include "support/temp_dir.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAView;
using achilles::algorithms::aba::SwapTorqueStep;
using achilles::algorithms::attachment::DriveStep;
using achilles::algorithms::attachment::InitStep;
using achilles::algorithms::attachment::ReadStep;
using achilles::interface::SimConfig;
using achilles::interface::Simulation;
using achilles::test_support::JointRow;
using achilles::test_support::LoadShaft;
using achilles::test_support::TempDir;
using achilles::util::TypeList;
namespace truth = achilles::interface::truth;

namespace {

constexpr float kDt = 0.004F;  // s per tick

// A shaft turned by one truth torque, its rate read by one truth sensor.
class ShaftScene : public ::testing::Test {
 protected:
  void SetUp() override { LoadShaft(dir_, sim_, "angular", ""); }

  template <typename... Steps>
  void Run() {
    sim_.Context().Step<TypeList<Steps...>>(kDt, SimConfig{});
  }

  TempDir dir_;
  Simulation sim_;
};

}  // namespace

// The effort applied lands on the write half of the shaft's torque, which
// the swap then hands ABA: the order every integrator's Effort list runs.
TEST_F(ShaftScene, DriveStepPutsTheEffortOnTheTorqueABAReadsNext) {
  sim_.Actuator<truth::Torque>("shaft_motor").Apply(2.0F);
  Run<DriveStep>();
  const auto row = JointRow(sim_, {"rig", "shaft"});
  const auto view = sim_.Context().ViewFor<ABAView>();
  EXPECT_FLOAT_EQ(
      (view.Load<ABAField::kJointTorqueNext, ScalarOperationT>(row)[0]), 2.0F
  );
  Run<SwapTorqueStep>();
  EXPECT_FLOAT_EQ(
      (view.Load<ABAField::kJointTorque, ScalarOperationT>(row)[0]), 2.0F
  );
}

// Each ReadStep publishes a new reading: the user's half flips to it.
TEST_F(ShaftScene, ReadStepPublishesANewReading) {
  const auto rate = sim_.Sensor<truth::JointVelocity>("shaft_rate");
  EXPECT_EQ(rate.Read().sequence, 0U);
  Run<ReadStep>();
  EXPECT_EQ(rate.Read().sequence, 1U);
  Run<ReadStep>();
  EXPECT_EQ(rate.Read().sequence, 2U);
}

// InitStep starts every attachment over: a reading's count back to 0.
TEST_F(ShaftScene, InitStepStartsEveryAttachmentOver) {
  Run<ReadStep>();
  Run<ReadStep>();
  Run<InitStep>();
  EXPECT_EQ(
      sim_.Sensor<truth::JointVelocity>("shaft_rate").Read().sequence, 0U
  );
}
