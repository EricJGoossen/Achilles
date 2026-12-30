// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The collision pair row set.

#pragma once

#include <string_view>

#include "policy/filter/group_mask_filter.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::row_sets {

// The scene fields a body's collision group and mask are given in: the broad
// phase's kCollisionGroup and kCollisionMask (broad_phase_data.hpp), read by
// name here before they're loaded.
// Example: GroupMaskFilter<CollisionMaskFields>
struct CollisionMaskFields {
  static constexpr std::string_view kGroup = "collision_group";  // bits
  static constexpr std::string_view kMask = "collision_mask";    // bits
};

// The pairs of bodies that might collide: one row per pair of
// TopologicalOrdering's body rows whose groups and masks allow it
// (PairOrdering, GroupMaskFilter). Every per-pair field of the collision
// pipeline is ordered by it, and every pass over pairs walks its topology.
using CollisionPairs = policy::ordering::PairOrdering<
    policy::ordering::TopologicalOrdering,
    policy::filter::GroupMaskFilter<CollisionMaskFields>>;

static_assert(policy::filter::PairFilterLike<
              policy::filter::GroupMaskFilter<CollisionMaskFields>>);
static_assert(policy::ordering::OrderingPolicyLike<CollisionPairs>);

}  // namespace achilles::algorithms::row_sets
