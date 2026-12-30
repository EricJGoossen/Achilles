// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/verlet/verlet_data.hpp: every field Velocity Verlet shares
// with ABA is ABA's own block, so the state it moves is the state ABA
// reads next. Compile-time only.
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/verlet/verlet_data.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::algorithms::verlet::VerletField;
using achilles::algorithms::verlet::VerletFieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              VerletField,
              VerletFieldTraits,
              VerletField::kJointSubspace,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointSubspace>::value);
static_assert(SameBlock<
              VerletField,
              VerletFieldTraits,
              VerletField::kJointAcceleration,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointAcceleration>::value);
static_assert(SameBlock<
              VerletField,
              VerletFieldTraits,
              VerletField::kJointVelocity,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointVelocity>::value);
static_assert(SameBlock<
              VerletField,
              VerletFieldTraits,
              VerletField::kJointPosition,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointPosition>::value);
