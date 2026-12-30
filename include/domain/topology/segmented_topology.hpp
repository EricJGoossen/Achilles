// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A topology whose rows are split into consecutive segments.

#pragma once

#include <cstddef>
#include <span>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"

namespace achilles::domain::topology {

// A JointTopology whose rows are split into consecutive runs: segment k is
// rows [segments[k], segments[k + 1]). Only a list ordering with several
// lists has one (each list's rows one segment -- see
// policy::ordering::ListOrdering); every other ordering's topology is a
// plain JointTopology and carries none of this.
// Example: for (k...) { walk rows SegmentBegin(k) .. SegmentEnd(k); }
class SegmentedTopology : public JointTopology {
 public:
  // The rows of `rows`, split at `segments`.
  //
  // rows: each row's source.
  // segments: each segment's first row, then the end.
  // Example: SegmentedTopology lists(topology, layout.InstanceOffsets());
  SegmentedTopology(JointTopology rows, std::span<const size_t> segments)
      : JointTopology(rows), segments_(segments) {}

  // How many segments there are.
  size_t SegmentCount() const {
    return segments_.empty() ? 0 : segments_.size() - 1;
  }
  // Segment k's first row.
  //
  // k: the segment.
  // Returns: its first row.
  // Requires: k < SegmentCount().
  // Example: std::size_t begin = rows.SegmentBegin(k);
  size_t SegmentBegin(size_t k) const {
    assert(k < SegmentCount());
    return segments_[k];
  }
  // One past segment k's last row.
  //
  // k: the segment.
  // Returns: its end.
  // Requires: k < SegmentCount().
  // Example: std::size_t end = rows.SegmentEnd(k);
  size_t SegmentEnd(size_t k) const {
    assert(k < SegmentCount());
    return segments_[k + 1];
  }

 private:
  std::span<const size_t> segments_;  // each segment's first row, then end
};
static_assert(TopologyLike<SegmentedTopology>);

}  // namespace achilles::domain::topology
