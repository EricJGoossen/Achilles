// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms/aba/aba_data.hpp: ABA's torque is one double-buffered
// block seen from both sides, its loaded fields go by the names the .arow
// uses, and its config starts at rest.
#include <gtest/gtest.h>

#include <string_view>
#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/shared_slots.hpp"
#include "engine/binding.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"

using achilles::algorithms::JointTorqueSlot;
using achilles::algorithms::aba::ABAConfig;
using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::policy::buffering::BufferSide;
using achilles::policy::buffering::DoubleBuffering;

// kJointTorque reads the half kJointTorqueNext writes the other of: one
// block, so what actuators accumulate reaches ABA after the swap.
static_assert(std::is_same_v<
              ABAFieldTraits<ABAField::kJointTorque>::Buffering,
              DoubleBuffering<JointTorqueSlot, BufferSide::kRead>>);
static_assert(std::is_same_v<
              ABAFieldTraits<ABAField::kJointTorqueNext>::Buffering,
              DoubleBuffering<JointTorqueSlot, BufferSide::kWrite>>);

// The loaded fields go by their .arow names; a scratch term is never loaded.
static_assert(
    ABAFieldTraits<ABAField::kJointPosition>::kName ==
    std::string_view("joint_position")
);
static_assert(
    ABAFieldTraits<ABAField::kRigidBodyInertia>::kName ==
    std::string_view("rigid_body_inertia")
);
static_assert(!achilles::engine::
                  FieldHasName<ABAField, ABAFieldTraits, ABAField::kUTerm>);
static_assert(!achilles::engine::FieldHasName<
              ABAField,
              ABAFieldTraits,
              ABAField::kJointTorque>);

// A default config is a base at rest at the origin, with no gravity: a scene
// with no config falls freely nowhere.
TEST(ABAConfig, DefaultsToABaseAtRest) {
  const ABAConfig config;
  EXPECT_FLOAT_EQ(config.world_base_transform.Rotation().W().get(0), 1.0F);
  EXPECT_FLOAT_EQ(config.base_velocity.Linear().X().get(0), 0.0F);
  EXPECT_FLOAT_EQ(config.base_acceleration.Linear().Z().get(0), 0.0F);
}
