// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The pairs of a pair ordering whose lane group a gate opens.

#pragma once

#include <cstddef>

#include "domain/topology/pair_topology.hpp"
#include "policy/range/all_range.hpp"
#include "policy/scan/gated_pair_scan.hpp"
#include "policy/source/pair_source.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"

namespace achilles::policy::traversal {

// PairTraversal over only the lane groups a gate opens (scan::GatedPairScan): a
// Step over pairs hands the gate right after the pair topology, e.g. one on the
// narrow phase's contact bits, so a solver's pair passes cost what its contacts
// do. Passes gated on the same field skip the same groups, so a skipped group's
// stale per-pair values are only read by passes that skip it too.
// Example: OpWalk<ContactForceOp, GatedPairTraversal<kForward, kLanes>>
template <Direction Dir, size_t Stride>
struct GatedPairTraversal : BaseTraversal<Dir, Stride> {
  // The row walk it runs over the pairs.
  using Walk = RowTraversal<
      Dir,
      Stride,
      source::PairSource,
      range::AllRange,
      scan::GatedPairScan>;

  // Walks every pair group the gate opens.
  //
  // Callable: an OpInvoker.
  // Rows: the bodies' topology, ignored.
  // callable: what's called.
  // pairs: the pair topology.
  // gate: which groups to visit.
  // Example: GatedPairTraversal<kForward, 8>::Apply(op, rows, pairs, gate);
  template <
      typename Callable,
      typename Rows,
      scan::PairGateLike Gate,
      typename... Rest>
  static constexpr void Apply(
      const Callable& callable,
      const Rows& /*rows*/,
      const domain::topology::PairTopology& pairs,
      const Gate& gate,
      const Rest&... /*rest*/
  ) {
    Walk::Apply(callable, pairs, gate);
  }

  // Runs the Op's Initialize at the pairs' row 0, whatever the gate opens.
  //
  // Callable: an OpInvoker with Initialize.
  // Rows: the bodies' topology, ignored.
  // callable: what's initialized.
  // rows: the bodies' topology.
  // pairs: the pair topology.
  // Example: GatedPairTraversal<kForward, 8>::InitOp(op, rows, pairs, gate);
  template <typename Callable, typename Rows, typename... Rest>
  static constexpr void InitOp(
      const Callable& callable,
      const Rows& rows,
      const domain::topology::PairTopology& pairs,
      const Rest&... /*rest*/
  ) {
    PairTraversal<Dir, Stride>::InitOp(callable, rows, pairs);
  }
};

static_assert(
    TraversalLike<GatedPairTraversal<Direction::kForward, 1>>,
    "GatedPairTraversal must satisfy TraversalLike concept"
);

}  // namespace achilles::policy::traversal
