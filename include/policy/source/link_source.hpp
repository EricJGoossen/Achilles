// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row's source is its link into another ordering.

#pragma once

#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "policy/source/base_source.hpp"

namespace achilles::policy::source {

// The row's link (ArgIndex::kLink): for a list ordering, the row in another
// ordering's space that entry is attached to (a sensor's joint). An Op reads
// that ordering's fields at kLink and its own at kTarget. Not batchable:
// links point anywhere. Initialize runs at row 0 of the list.
// Example: using Source = LinkSource;
struct LinkSource : BaseSource {
  static constexpr bool kBatchable = false;  // runs one row at a time

  // A row's link.
  //
  // Stride: 1.
  // links: the list's topology.
  // row: the row.
  // Returns: its link.
  // Example: LinkSource::Of<1>(lists, row);
  template <size_t Stride, domain::topology::TopologyLike Topology>
  static constexpr size_t Of(const Topology& links, size_t row) {
    return links[row];
  }
};
static_assert(SourceLike<LinkSource>);

}  // namespace achilles::policy::source
