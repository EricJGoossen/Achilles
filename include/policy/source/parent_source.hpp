// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row group's source is its parent's group, or the one parent row its
// lanes share.

#pragma once

#include <cstddef>
#include <cstdint>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/source/base_source.hpp"

namespace achilles::policy::source {

// The row's parent group, in the same row space (ArgIndex::kParent): a tree
// ordering's topology. Batchable, since the planner keeps a parent out of its
// child's lane group (JointTopology::IsBatchSafe). Initialize runs at row 0's
// parent: the base row, seeded before the walk.
// Example: using Source = ParentSource;
struct ParentSource : BaseSource {
  static constexpr bool kBatchable = true;  // runs a lane group at a time

  // A group's parent group.
  //
  // Stride: rows per group.
  // parents: the tree topology.
  // group: the group.
  // Returns: its parent group.
  // Example: ParentSource::Of<8>(topology, group);
  template <size_t Stride, domain::topology::TopologyLike Topology>
  static constexpr size_t Of(const Topology& parents, size_t group) {
    return parents[group * Stride] / Stride;
  }
  // Whether a group's lanes all hang off one parent row, rather than lane i off
  // lane i of the parent's group: copies of an archetype attached to a
  // single-copy joint. Lane-aligned parents never repeat a row in lanes 0 and
  // 1, so those two decide it.
  //
  // Stride: rows per group.
  // parents: the tree topology.
  // group: the group.
  // Returns: whether its parent is one shared row.
  // Example: if (ParentSource::SharesParent<8>(topology, group)) { ... }
  template <size_t Stride, domain::topology::TopologyLike Topology>
  static constexpr bool SharesParent(const Topology& parents, size_t group) {
    if constexpr (Stride == 1) {
      return false;
    } else {
      return parents[group * Stride] == parents[(group * Stride) + 1];
    }
  }

  // The row a group sharing its parent reads splatted and sums into, naming the
  // lanes whose parent it is, so padding lanes (whose parent is the base row)
  // never add into it.
  //
  // Stride: rows per group.
  // parents: the tree topology.
  // group: the group.
  // Returns: its parent row, broadcast.
  // Requires: SharesParent<Stride>(parents, group).
  // Example: ParentSource::SharedParent<8>(topology, group);
  template <size_t Stride, domain::topology::TopologyLike Topology>
  static constexpr policy::indexing::BroadcastIndex SharedParent(
      const Topology& parents, size_t group
  ) {
    const size_t parent = parents[group * Stride];
    std::uint64_t lanes = 0;
    for (size_t lane = 0; lane < Stride; ++lane) {
      if (parents[(group * Stride) + lane] == parent) {
        lanes |= std::uint64_t{1} << lane;
      }
    }
    return {parent, lanes};
  }

  // Where Initialize runs: row 0's parent group, the base row.
  //
  // Stride: rows per group.
  // parents: the tree topology.
  // Returns: the base row's group.
  // Example: ParentSource::InitRow<8>(topology);
  template <size_t Stride, domain::topology::TopologyLike Topology>
  static constexpr size_t InitRow(const Topology& parents) {
    return parents[0] / Stride;
  }
};
static_assert(SourceLike<ParentSource>);

}  // namespace achilles::policy::source
