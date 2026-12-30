// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row's parent or link: what a traversal walks.
// Doc: docs/code/domain_topology_joint_topology.md

#pragma once

#include <cassert>
#include <cstddef>
#include <span>

#include "domain/topology/topology_contract.hpp"

namespace achilles::domain::topology {

// Each row's source index, as its ordering planned it: a parent for a tree
// ordering, a link into another ordering for a list one. What a traversal
// walks. A view over an array it doesn't own, so it's trivially copyable.
// Example: std::size_t parent = topology[row];
class JointTopology {
 public:
  // A topology over `parents`. Checks nothing: only the planner knows which
  // invariants its rows promise (IsForwardSafe, IsBatchSafe).
  //
  // parents: each padded row's source, or the base row.
  // lane_size: the lane width `parents` was padded to (OrderingPlan's), taken
  //   as given: a batch's lane count follows its element width, so a hardcoded
  //   one would validate padding built for another.
  // Example: JointTopology topology(plan.parents, plan.lane_size);
  JointTopology(std::span<const size_t> parents, size_t lane_size)
      : parents_(parents), lane_size_(lane_size) {}

  // How many rows it holds, padding included.
  size_t Size() const { return parents_.size(); }

  // Row i's source.
  //
  // i: the row.
  // Returns: its source row.
  // Requires: i < Size().
  // Example: std::size_t parent = topology[row];
  size_t operator[](size_t i) const {
    assert(i < parents_.size());
    return parents_[i];
  }

  // Whether every row's parent comes strictly earlier or is out of range (the
  // base row): what one forward TreeTraversal needs to see a parent computed
  // before its child. TopologicalOrdering guarantees it; LinearOrdering only
  // with no dependencies within an archetype.
  //
  // Returns: true if forward-safe.
  // Example: assert(plan.Topology().IsForwardSafe());
  bool IsForwardSafe() const {
    size_t size = Size();
    for (size_t row = 0; row < size; ++row) {
      size_t parent = parents_[row];
      if (parent >= row && parent < size) {
        return false;
      }
    }
    return true;
  }

  // Whether no row and its source share a lane group: what a batched
  // TreeTraversal needs, so a group never reads a parent it is still writing.
  // Only meaningful for parents in the same row space, so the tree orderings
  // assert it, not every topology.
  //
  // Returns: true if batch-safe.
  // Example: assert(plan.Topology().IsBatchSafe());
  bool IsBatchSafe() const {
    size_t lane_size = lane_size_;

    if (lane_size <= 1) {
      return true;
    }
    size_t size = Size();
    for (size_t i = 0; i < size; ++i) {
      size_t parent = (*this)[i];
      if (parent >= size) {
        continue;
      }
      if (parent / lane_size == i / lane_size) {
        return false;
      }
    }
    return true;
  }

 private:
  std::span<const size_t> parents_;  // per row, its source
  size_t lane_size_;                 // the lane width it's padded to
};
static_assert(TopologyLike<JointTopology>);

}  // namespace achilles::domain::topology
