// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/euler/euler_data.hpp: every field semi-implicit Euler
// shares with ABA is ABA's own block, so the state it moves is the state ABA
// reads next. Compile-time only.
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/euler/euler_data.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::algorithms::euler::EulerField;
using achilles::algorithms::euler::EulerFieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              EulerField,
              EulerFieldTraits,
              EulerField::kJointSubspace,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointSubspace>::value);
static_assert(SameBlock<
              EulerField,
              EulerFieldTraits,
              EulerField::kJointAcceleration,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointAcceleration>::value);
static_assert(SameBlock<
              EulerField,
              EulerFieldTraits,
              EulerField::kJointVelocity,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointVelocity>::value);
static_assert(SameBlock<
              EulerField,
              EulerFieldTraits,
              EulerField::kJointPosition,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointPosition>::value);

// The check itself tells blocks apart: q is not qd.
static_assert(!SameBlock<
              EulerField,
              EulerFieldTraits,
              EulerField::kJointVelocity,
              ABAField,
              ABAFieldTraits,
              ABAField::kJointPosition>::value);
