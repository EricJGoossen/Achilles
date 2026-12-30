// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/traversal/base_traversal.hpp, checked
// against its concept. Compile-time only.
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"

using achilles::policy::traversal::Direction;
using achilles::policy::traversal::ForwardLinearTraversal;
using achilles::policy::traversal::TraversalLike;

namespace {

// Exactly what TraversalLike requires: a direction, and Apply and InitOp
// over the rows. Visits nothing.
struct TraversalArchetype {
  static constexpr Direction kDirection = Direction::kForward;
  template <typename Callable, typename Topology>
  static void Apply(Callable& /*callable*/, const Topology& /*rows*/) {}
  template <typename Callable, typename Topology>
  static void InitOp(Callable& /*callable*/, const Topology& /*rows*/) {}
};
static_assert(TraversalLike<TraversalArchetype>);
static_assert(TraversalLike<ForwardLinearTraversal>);
static_assert(!TraversalLike<int>);

}  // namespace
