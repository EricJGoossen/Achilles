// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/ordering/base_ordering.hpp, checked
// against its concept. Compile-time only.
#include <cstddef>
#include <span>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "policy/ordering/base_ordering.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::topology::OrderingPlan;
using achilles::policy::ordering::OrderingPolicyLike;

namespace {

// Exactly what OrderingPolicyLike requires. Nothing else.
struct OrderingPolicyArchetype {
  static OrderingPlan Build(
      std::span<const Archetype> tree, std::size_t lane_size
  );
};
static_assert(OrderingPolicyLike<OrderingPolicyArchetype>);

}  // namespace
