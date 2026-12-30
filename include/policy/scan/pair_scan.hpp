// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each pair group against its partners' group, with which lanes are real.

#pragma once

#include <cstddef>
#include <cstdint>

#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"

namespace achilles::policy::scan {

// A PairTraversal's visit: each lane group of a pair ordering with its
// partners, handed the partners' lane group as a third index
// (ArgIndex::kPartner) and which lanes are pairs as a fourth
// (ArgIndex::kStructure).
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
  template <size_t Stride, typename Callable, typename... Rest>
  static constexpr void Visit(
      const Callable& callable,
      const domain::topology::PairTopology& pairs,
      size_t group,
      const policy::indexing::BroadcastIndex& source,
      const Rest&... /*rest*/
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
};
static_assert(ScanLike<PairScan>);

}  // namespace achilles::policy::scan
