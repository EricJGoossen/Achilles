// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::actuation::TruthActuator: an effort applied exactly, for
// one tick.
#include <gtest/gtest.h>

#include "domain/actuation/truth_actuator.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::actuation::EffortCommand;
using achilles::domain::actuation::EffortOutput;
using achilles::domain::actuation::truth::Force;
using achilles::domain::actuation::truth::Torque;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::attachment::EffortKind;
using achilles::domain::attachment::NoState;
using Vector3 = achilles::domain::math::Vector3<float>;

// Drive reports the summed effort and clears it: a truth actuator's effort
// lasts the one tick, so it must be given again before every Step.
TEST(TruthActuator, AppliesTheEffortOnceThenClearsIt) {
  const Torque torque({}, Vector3(0.0F, 0.0F, 1.0F));
  EffortCommand command{.effort = 1.5F};
  NoState state;
  EffortOutput out;
  torque.Drive(AttachmentTick{}, &command, &state, &out);
  EXPECT_FLOAT_EQ(out.effort, 1.5F);
  EXPECT_FLOAT_EQ(command.effort, 0.0F);
}

// Each kind pushes its own way and is listed under its own name in a .arow.
TEST(TruthActuator, EachKindHasItsEffortAndListName) {
  EXPECT_EQ(Torque::kEffort, EffortKind::kAngular);
  EXPECT_EQ(Force::kEffort, EffortKind::kLinear);
  EXPECT_EQ(Torque::kListName, "angular");
  EXPECT_EQ(Force::kListName, "linear");
}
