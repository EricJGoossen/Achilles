// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/narrow_phase/narrow_phase_data.hpp: the contacts it
// writes are the blocks the contact solver reads. (What it reads of the broad
// phase is checked with the broad phase's data.) Compile-time only.
#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::contact_solver::ContactSolverField;
using achilles::algorithms::contact_solver::ContactSolverFieldTraits;
using achilles::algorithms::narrow_phase::NarrowPhaseField;
using achilles::algorithms::narrow_phase::NarrowPhaseFieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kContactNormal,
              ContactSolverField,
              ContactSolverFieldTraits,
              ContactSolverField::kContactNormal>::value);
static_assert(SameBlock<
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kContactDistance,
              ContactSolverField,
              ContactSolverFieldTraits,
              ContactSolverField::kContactDistance>::value);
static_assert(SameBlock<
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kContactPoint,
              ContactSolverField,
              ContactSolverFieldTraits,
              ContactSolverField::kContactPoint>::value);
static_assert(SameBlock<
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kContactActive,
              ContactSolverField,
              ContactSolverFieldTraits,
              ContactSolverField::kContactActive>::value);
static_assert(SameBlock<
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kCollisionMargin,
              ContactSolverField,
              ContactSolverFieldTraits,
              ContactSolverField::kCollisionMargin>::value);
