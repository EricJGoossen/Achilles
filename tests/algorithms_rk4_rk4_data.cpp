// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/rk4/rk4_data.hpp: every field RK4 shares
// with ABA is ABA's own block, so the state it moves is the state ABA
// reads next. Compile-time only.
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/rk4/rk4_data.hpp"
#include "engine/binding.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::algorithms::rk4::RK4Field;
using achilles::algorithms::rk4::RK4FieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kJointSubspace,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointSubspace>::value);
static_assert(SameBlock<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kJointAcceleration,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointAcceleration>::value);
static_assert(SameBlock<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kJointVelocity,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointVelocity>::value);
static_assert(SameBlock<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kJointPosition,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointPosition>::value);

// Its scratch is its own: private, never loaded.
static_assert(!achilles::engine::FieldHasSlot<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kStartPosition>);
static_assert(!achilles::engine::FieldHasName<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kStartPosition>);
static_assert(!achilles::engine::FieldHasSlot<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kStartVelocity>);
static_assert(!achilles::engine::FieldHasName<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kStartVelocity>);
static_assert(!achilles::engine::FieldHasSlot<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kVelocitySum>);
static_assert(!achilles::engine::FieldHasName<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kVelocitySum>);
static_assert(!achilles::engine::FieldHasSlot<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kAccelerationSum>);
static_assert(!achilles::engine::FieldHasName<
              RK4Field,
              RK4FieldTraits,
              RK4Field::kAccelerationSum>);
