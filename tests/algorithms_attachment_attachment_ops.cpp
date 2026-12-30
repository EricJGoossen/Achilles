// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::attachment's ops on a real kind: DriveOp runs an
// actuator and adds its effort on, InitOp clears it, and each input reads the
// field it's bound to.
#include <gtest/gtest.h>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/attachment/attachment_ops.hpp"
#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "domain/actuation/truth_actuator.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"

using achilles::algorithms::attachment::AttachmentField;
using achilles::algorithms::attachment::DriveOp;
using achilles::algorithms::attachment::InitOp;
using achilles::algorithms::attachment::kInputFieldOf;
using achilles::algorithms::attachment_kinds::ClockInput;
using achilles::algorithms::attachment_kinds::KindCommand;
using achilles::algorithms::attachment_kinds::KindOutput;
using achilles::algorithms::attachment_kinds::KindState;
using achilles::algorithms::attachment_kinds::OwnInput;
using achilles::domain::actuation::truth::Torque;
using achilles::domain::clock::SimClock;
namespace quantity = achilles::domain::attachment::quantity;
using Matrix6x6 = achilles::domain::math::Matrix<float, 6, 6>;
using Vector3 = achilles::domain::math::Vector3<float>;
using Force = achilles::domain::spatial::SpatialForce<float>;

// An own input reads the attachments' own field; a foreign one a field
// past kFirstInput, which aliases its source's block.
static_assert(
    kInputFieldOf<OwnInput<quantity::VisualPose>> ==
    AttachmentField::kVisualPose
);
static_assert(kInputFieldOf<ClockInput> >= AttachmentField::kFirstInput);

namespace {

// A hinge about z.
Matrix6x6 HingeAboutZ() {
  Matrix6x6 s = Matrix6x6::Zero();
  s(2, 0) = 1.0F;
  return s;
}

}  // namespace

// A due drive reports the commanded effort and adds it onto the joint's
// torque: what a tick's actuators leave for the swap.
TEST(DriveOp, RunsTheActuatorAndAddsItsEffort) {
  const Torque torque({}, Vector3(0.0F, 0.0F, 1.0F));
  const DriveOp<Torque> op(0.004F);
  KindCommand<Torque> command;
  command.value.effort = 1.5F;
  KindState<Torque> state;
  KindOutput<Torque> out;
  Force tau = Force::Zero();
  op(torque,
     SimClock{},
     HingeAboutZ(),
     KindOutput<Torque>{},
     &command,
     &state,
     &out,
     &tau);
  EXPECT_FLOAT_EQ(out.value.value.effort, 1.5F);
  EXPECT_FLOAT_EQ(tau[0], 1.5F);
}

// Init clears a command and output left over, so a restarted attachment
// starts fresh.
TEST(InitOp, ClearsTheCommandAndOutput) {
  const Torque torque({}, Vector3(0.0F, 0.0F, 1.0F));
  const InitOp<Torque> op;
  KindCommand<Torque> command;
  command.value.effort = 3.0F;
  KindState<Torque> state;
  KindOutput<Torque> out;
  out.value.sequence = 9;
  op(torque, &command, &state, &out);
  EXPECT_FLOAT_EQ(command.value.effort, 0.0F);
  EXPECT_EQ(out.value.sequence, 0U);
}
