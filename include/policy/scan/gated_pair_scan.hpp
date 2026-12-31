// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// PairScan over only the pair groups a gate opens, and the gate.

#pragma once

#include <concepts>
#include <cstddef>

#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/scan/pair_scan.hpp"

namespace achilles::policy::scan {

// Guarantees T says whether a pass visits a lane group of pairs.
template <typename T>
concept PairGateLike = requires(const T& gate, size_t group) {
  { gate.Open(group) } -> std::convertible_to<bool>;
};

// Which lane groups of a pair ordering a gated pass visits this tick: those
// whose word isn't zero, in a field of one word per group (GroupIndexing) like
// the broad phase's overlap bits or the narrow phase's contact bits.
// Example: PairGate<Cursor, std::int32_t> gate{cursor};
template <typename Cursor, typename Word>
struct PairGate {
  Cursor cursor;  // the gate field

  // Whether `group`'s word is nonzero.
  //
  // group: the pair group.
  // Returns: whether a gated pass visits it.
  // Example: if (gate.Open(group)) { ... }
  bool Open(size_t group) const {
    const auto word = cursor.template Load<Word>(group);
    return word != decltype(word){};
  }
};

// The gate on field F of `view`, for a Step to hand its gated passes after the
// pair topology (GatedPairTraversal).
//
// F: the gate field, one word per pair group.
// View: the view's type.
// view: the view F is in.
// Returns: the gate.
// Example: auto gate = MakePairGate<Field::kContactActive>(view);
template <auto F, typename View>
auto MakePairGate(const View& view) {
  return PairGate<
      typename View::template FieldCursor<F>,
      typename View::template Scalar<F>>{view.template Field<F>()};
}

// PairScan for only the lane groups a gate opens, so a pass's cost follows the
// groups that matter this tick, not every pair. Nothing is loaded or stored
// for a skipped group, so an Op run this way must have nothing to leave there:
// its reductions add zero, and its per-pair outputs are read only by passes
// gated the same way.
// Example: using Scan = GatedPairScan;
struct GatedPairScan : BaseScan {
  static constexpr bool kBatchable = true;  // runs a lane group at a time

  // PairScan's call for the group, if the gate opens it.
  //
  // Stride: rows per group.
  // Callable: callable as callable(group, source, partner_group, structure).
  // callable: what's called.
  // pairs: the pair topology.
  // group: the group visited.
  // source: its source row, broadcast.
  // gate: which groups to visit.
  // Example: GatedPairScan::Visit<8>(invoke, pairs, group, source, gate);
  template <
      size_t Stride,
      typename Callable,
      PairGateLike Gate,
      typename... Rest>
  static constexpr void Visit(
      const Callable& callable,
      const domain::topology::PairTopology& pairs,
      size_t group,
      const policy::indexing::BroadcastIndex& source,
      const Gate& gate,
      const Rest&... rest
  ) {
    if (gate.Open(group)) {
      PairScan::Visit<Stride>(callable, pairs, group, source, rest...);
    }
  }
};
static_assert(ScanLike<GatedPairScan>);

}  // namespace achilles::policy::scan
