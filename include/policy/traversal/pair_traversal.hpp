// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Every pair of a pair ordering, a lane group of partners per source row.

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
#include "policy/traversal/row_traversal.hpp"

namespace achilles::policy::traversal {

// Every lane group of a pair ordering, handed its source (kSource, broadcast),
// its partners (kPartner) and which lanes are pairs (kStructure): what a broad
// phase, narrow phase or contact solver walks. A Step over pairs is given the
// pair topology after the bodies' rows, since it usually shares a Step with
// passes over the bodies. Its Initialize runs even with no pairs, since it may
// start a whole-sim reduction.
// Example: OpWalk<SweptBoxOverlapOp, PairTraversal<kForward, kLanes>>
template <Direction Dir, size_t Stride>
struct PairTraversal : BaseTraversal<Dir, Stride> {
  // The row walk it runs over the pairs.
  using Walk = RowTraversal<
      Dir,
      Stride,
      source::PairSource,
      range::AllRange,
      scan::PairScan>;

  // Walks every pair group.
  //
  // Callable: an OpInvoker.
  // Rows: the bodies' topology, ignored.
  // callable: what's called.
  // pairs: the pair topology.
  // Example: PairTraversal<kForward, 8>::Apply(invoker, rows, pairs);
  template <typename Callable, typename Rows, typename... Rest>
  static constexpr void Apply(
      const Callable& callable,
      const Rows& /*rows*/,
      const domain::topology::PairTopology& pairs,
      const Rest&... /*rest*/
  ) {
    Walk::Apply(callable, pairs);
  }

  // Runs the Op's Initialize at the pairs' row 0.
  //
  // Callable: an OpInvoker with Initialize.
  // Rows: the bodies' topology, ignored.
  // callable: what's initialized.
  // pairs: the pair topology.
  // Example: PairTraversal<kForward, 8>::InitOp(invoker, rows, pairs);
  template <typename Callable, typename Rows, typename... Rest>
  static constexpr void InitOp(
      const Callable& callable,
      const Rows& /*rows*/,
      const domain::topology::PairTopology& pairs,
      const Rest&... /*rest*/
  ) {
    callable.Initialize(source::PairSource::InitRow<Stride>(pairs));
  }
};

// Every pair, one row at a time, first to last.
using ForwardPairTraversal = PairTraversal<Direction::kForward, 1>;

// Every pair, one row at a time, last to first.
using BackwardPairTraversal = PairTraversal<Direction::kBackward, 1>;

static_assert(
    TraversalLike<ForwardPairTraversal>,
    "ForwardPairTraversal must satisfy TraversalLike concept"
);

static_assert(
    TraversalLike<BackwardPairTraversal>,
    "BackwardPairTraversal must satisfy TraversalLike concept"
);

}  // namespace achilles::policy::traversal
