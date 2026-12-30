// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One call for the whole sim, at its single global row.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/traversal/base_traversal.hpp"

namespace achilles::policy::traversal {

// One call, at index 0: for an Op over a value the whole sim shares
// (GlobalIndexing fields), such as a solver turning the sums a reduction pass
// just left into its next step length. Ignores what the Step's other passes
// take, so it shares their Ops list. Always Stride 1.
// Example: OpWalk<NextStepOp, GlobalTraversal>
struct GlobalTraversal : BaseTraversal<Direction::kForward, 1> {
  // Calls once, at (0, 0).
  //
  // Callable: an OpInvoker.
  // callable: what's called.
  // Example: GlobalTraversal::Apply(invoker, rows);
  template <typename Callable, typename... Rest>
  static constexpr void Apply(const Callable& callable, const Rest&...) {
    callable(0, 0);
  }

  // Runs the Op's Initialize at index 0.
  //
  // Callable: an OpInvoker with Initialize.
  // callable: what's initialized.
  // Example: GlobalTraversal::InitOp(invoker, rows);
  template <typename Callable, typename... Rest>
  static constexpr void InitOp(const Callable& callable, const Rest&...) {
    callable.Initialize(0);
  }
};

static_assert(
    TraversalLike<GlobalTraversal>,
    "GlobalTraversal must satisfy TraversalLike concept"
);

}  // namespace achilles::policy::traversal
