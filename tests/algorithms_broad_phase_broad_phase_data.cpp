// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/broad_phase/broad_phase_data.hpp: the broad phase reads
// ABA's world poses, and the shape, pose and candidate bits it ends on are
// the blocks the narrow phase reads. Compile-time only.
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "engine/binding.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAFieldTraits;
using achilles::algorithms::broad_phase::BroadPhaseField;
using achilles::algorithms::broad_phase::BroadPhaseFieldTraits;
using achilles::algorithms::narrow_phase::NarrowPhaseField;
using achilles::algorithms::narrow_phase::NarrowPhaseFieldTraits;
using achilles::test_support::SameBlock;

static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kWorldTransform,
              ABAField,
              ABAFieldTraits,
              ABAField::kWorldTransform>::value);
static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kCollisionExtents,
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kCollisionExtents>::value);
static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kCollisionRadius,
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kCollisionRadius>::value);
static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kCollisionMargin,
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kCollisionMargin>::value);
static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kWorldShapePose,
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kWorldShapePose>::value);
static_assert(SameBlock<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kBoundsOverlap,
              NarrowPhaseField,
              NarrowPhaseFieldTraits,
              NarrowPhaseField::kBoundsOverlap>::value);

// Groups and masks are its own, loaded from the scene.
static_assert(achilles::engine::FieldHasName<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kCollisionGroup>);
static_assert(!achilles::engine::FieldHasSlot<
              BroadPhaseField,
              BroadPhaseFieldTraits,
              BroadPhaseField::kCollisionMask>);
