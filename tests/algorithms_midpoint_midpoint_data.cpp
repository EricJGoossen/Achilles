// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/midpoint/midpoint_data.hpp: every field implicit midpoint
// shares with ABA is ABA's own block, so the state it moves is the state ABA
// reads next. Compile-time only.
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/midpoint/midpoint_data.hpp"
#include "engine/binding.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::algorithms::midpoint::MidpointField;
using achilles::algorithms::midpoint::MidpointFieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kJointSubspace,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointSubspace>::value);
static_assert(SameBlock<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kJointAcceleration,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointAcceleration>::value);
static_assert(SameBlock<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kJointVelocity,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointVelocity>::value);
static_assert(SameBlock<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kJointPosition,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointPosition>::value);

// Its scratch is its own: private, never loaded.
static_assert(!achilles::engine::FieldHasSlot<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kStartPosition>);
static_assert(!achilles::engine::FieldHasName<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kStartPosition>);
static_assert(!achilles::engine::FieldHasSlot<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kStartVelocity>);
static_assert(!achilles::engine::FieldHasName<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kStartVelocity>);
static_assert(!achilles::engine::FieldHasSlot<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kNextVelocity>);
static_assert(!achilles::engine::FieldHasName<
              MidpointField,
              MidpointFieldTraits,
              MidpointField::kNextVelocity>);
