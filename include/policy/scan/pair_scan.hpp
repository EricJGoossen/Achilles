// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each pair group against its partners' group, with which lanes are real, and
// the gate that skips groups.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>

#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"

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

// A pair traversal's visit: each lane group of a pair ordering with its
// partners, handed the partners' lane group as a third index
// (ArgIndex::kPartner) and which lanes are pairs as a fourth
// (ArgIndex::kStructure). Given a gate too, it skips the groups the gate
// closes, so a pass's cost follows the groups that matter this tick. Nothing
// is loaded or stored for a skipped group, so an Op run gated must have nothing
// to leave there: its reductions add zero, and its per-pair outputs are read
// only by passes gated the same way.
// Example: using Scan = PairScan;
struct PairScan : BaseScan {
  static constexpr bool kBatchable = true;  // runs a lane group at a time

  // Calls once per group, with its partners' group and which lanes are pairs.
  //
  // Stride: rows per group.
  // Callable: callable as callable(group, source, partner_group, structure).
  // callable: what's called.
  // pairs: the pair topology.
  // group: the group visited.
  // source: its source row, broadcast.
  // Example: PairScan::Visit<8>(invoke, pairs, group, source);
  template <size_t Stride, typename Callable>
  static constexpr void Visit(
      const Callable& callable,
      const domain::topology::PairTopology& pairs,
      size_t group,
      const policy::indexing::BroadcastIndex& source
  ) {
    size_t partner_group = 0;
    std::uint64_t lanes = 0;
    for (size_t lane = 0; lane < Stride; ++lane) {
      const size_t partner = pairs.Partner((group * Stride) + lane);
      if (partner != domain::topology::PairTopology::kNoPartner) {
        partner_group = partner / Stride;
        lanes |= std::uint64_t{1} << lane;
      }
    }
    callable(group, source, partner_group, PairStructure{lanes});
  }
  // The same, only if the gate opens the group.
  //
  // Stride: rows per group.
  // Callable: callable as callable(group, source, partner_group, structure).
  // Gate: the gate's type.
  // callable: what's called.
  // pairs: the pair topology.
  // group: the group visited.
  // source: its source row, broadcast.
  // gate: which groups to visit.
  // Example: PairScan::Visit<8>(invoke, pairs, group, source, gate);
  template <size_t Stride, typename Callable, PairGateLike Gate>
  static constexpr void Visit(
      const Callable& callable,
      const domain::topology::PairTopology& pairs,
      size_t group,
      const policy::indexing::BroadcastIndex& source,
      const Gate& gate
  ) {
    if (gate.Open(group)) {
      Visit<Stride>(callable, pairs, group, source);
    }
  }
};
static_assert(ScanLike<PairScan>);

}  // namespace achilles::policy::scan
