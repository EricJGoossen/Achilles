// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::actuation::Actuator, every actuator kind's base: its axis's
// checks, its effort spread onto a joint's coordinates, its rate along the
// axis, and the Update that runs Drive when due. Exercised through the
// simplest real kind, truth::Torque.
#include <gtest/gtest.h>

#include "domain/actuation/truth_actuator.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"

using achilles::domain::actuation::EffortCommand;
using achilles::domain::actuation::EffortOutput;
using achilles::domain::actuation::truth::Force;
using achilles::domain::actuation::truth::Torque;
using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::attachment::NoState;
using achilles::domain::attachment::Reading;
using achilles::domain::clock::SimClock;
using Matrix6x6 = achilles::domain::math::Matrix<float, 6, 6>;
using Vector3 = achilles::domain::math::Vector3<float>;
using SpatialForce = achilles::domain::spatial::SpatialForce<float>;
using SpatialVelocity = achilles::domain::spatial::SpatialVelocity<float>;

namespace {

// A hinge about z: its one coordinate turns the body about +z.
Matrix6x6 HingeAboutZ() {
  Matrix6x6 s = Matrix6x6::Zero();
  s(2, 0) = 1.0F;
  return s;
}

}  // namespace

// An axis the joint can move along is accepted, and one it can't, or a zero
// one, is refused by name: Configure's check on a scene's actuators.
TEST(ActuatorAxis, AcceptsOnlyAnAxisTheJointMovesAlong) {
  EXPECT_FALSE(Torque({}, Vector3(0.0F, 0.0F, 1.0F))
                   .WhyInvalidAxis(HingeAboutZ())
                   .has_value());
  EXPECT_TRUE(Torque({}, Vector3(1.0F, 0.0F, 0.0F))
                  .WhyInvalidAxis(HingeAboutZ())
                  .has_value());
  EXPECT_TRUE(Torque({}, Vector3(0.0F, 0.0F, 0.0F))
                  .WhyInvalidAxis(HingeAboutZ())
                  .has_value());
  // A force along z, on a hinge that only turns: no linear freedom.
  EXPECT_TRUE(Force({}, Vector3(0.0F, 0.0F, 1.0F))
                  .WhyInvalidAxis(HingeAboutZ())
                  .has_value());
}

// The axis is normalized once configured, so its effort is in N m.
TEST(ActuatorAxis, NormalizesItsAxis) {
  Torque torque({}, Vector3(0.0F, 0.0F, 3.0F));
  torque.NormalizeAxis();
  EXPECT_FLOAT_EQ(torque.Axis().Z(), 1.0F);
}

// An effort adds onto the joint coordinate its axis drives, and onto
// nothing else; two actuators on one joint add.
TEST(ActuatorEffort, AddsOntoTheCoordinateItsAxisDrives) {
  const Torque torque({}, Vector3(0.0F, 0.0F, 1.0F));
  SpatialForce tau = SpatialForce::Zero();
  torque.AddEffort(HingeAboutZ(), 2.0F, &tau);
  torque.AddEffort(HingeAboutZ(), 0.5F, &tau);
  EXPECT_FLOAT_EQ(tau[0], 2.5F);
  for (int i = 1; i < 6; ++i) {
    EXPECT_FLOAT_EQ(tau[i], 0.0F);
  }
}

// The rate along the axis is the joint's motion projected onto it: what a
// motor's back-EMF and friction read.
TEST(ActuatorRate, IsTheJointsMotionAlongTheAxis) {
  const Torque torque({}, Vector3(0.0F, 0.0F, 1.0F));
  const SpatialVelocity qd(3.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
  EXPECT_FLOAT_EQ(torque.Rate(HingeAboutZ(), qd), 3.0F);
}

// A due Update runs Drive and stamps the reading; one not due carries the
// last forward and leaves the command for the next.
TEST(ActuatorUpdate, DrivesWhenDueAndCarriesForwardOtherwise) {
  const Torque torque(AttachmentOptions{.period = 1.0F}, Vector3(0, 0, 1));
  EffortCommand command{.effort = 4.0F};
  NoState state;
  Reading<EffortOutput> out;
  torque.Update(
      SimClock{}, 0.01F, Reading<EffortOutput>{}, &command, &state, &out
  );
  EXPECT_FLOAT_EQ(out.value.effort, 4.0F);
  EXPECT_EQ(out.sequence, 1U);

  command.effort = 9.0F;
  const Reading<EffortOutput> last = out;
  torque.Update(
      SimClock{.time = 0.5, .tick = 50}, 0.01F, last, &command, &state, &out
  );
  EXPECT_FLOAT_EQ(out.value.effort, 4.0F);
  EXPECT_EQ(out.sequence, 1U);
  EXPECT_FLOAT_EQ(command.effort, 9.0F);
}
