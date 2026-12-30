// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each pair group's source row, broadcast to every lane.

#pragma once

#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/source/base_source.hpp"

namespace achilles::policy::source {

// The row group's source (ArgIndex::kSource): for a pair ordering, the one row
// of another ordering each lane group pairs against, handed as a
// BroadcastIndex -- read splatted across every lane, and summed into when
// written. Batchable, since a group shares its source. Initialize runs at row
// 0 of the pairs.
// Example: using Source = PairSource;
struct PairSource : BaseSource {
  static constexpr bool kBatchable = true;  // runs a lane group at a time

  // A group's source row.
  //
  // Stride: rows per group.
  // pairs: the pair topology.
  // group: the group.
  // Returns: its source, broadcast.
  // Example: PairSource::Of<8>(pairs, group);
  template <size_t Stride>
  static constexpr policy::indexing::BroadcastIndex Of(
      const domain::topology::PairTopology& pairs, size_t group
  ) {
    return {pairs[group * Stride]};
  }
};
static_assert(SourceLike<PairSource>);

}  // namespace achilles::policy::source
