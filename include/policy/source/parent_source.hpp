// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row group's source is its parent's group.

#pragma once

#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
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
