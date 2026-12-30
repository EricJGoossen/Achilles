// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Every instance on its own, in archetype order: the default ordering.

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/joint_topology.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::ordering {

// No dependency between instances: every one stands alone, so nothing is
// pushed to a later row the way TopologicalOrdering pushes a child after its
// parent. Each archetype's block is still consolidated and lane-padded, from
// identity local orders.
// Example: using Ordering = LinearOrdering;
struct LinearOrdering : public BaseOrdering {
  // Plans every archetype's instances in identity order, block by block.
  //
  // tree: every archetype.
  // lane_size: the lane width.
  // Returns: the plan.
  // Example: OrderingPlan plan = LinearOrdering::Build(archetypes, 8);
  static domain::topology::OrderingPlan Build(
      std::span<const Archetype> tree, std::size_t lane_size
  );
};

static_assert(OrderingPolicyLike<LinearOrdering>);

}  // namespace achilles::policy::ordering
