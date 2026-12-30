// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/range/base_range.hpp, checked against its
// concept. Compile-time only.
#include <cstddef>

#include "domain/topology/segmented_topology.hpp"
#include "policy/range/base_range.hpp"

using achilles::domain::topology::SegmentedTopology;
using achilles::policy::range::RangeLike;

namespace {

// Exactly what RangeLike requires: an empty type with Begin and End.
struct RangeArchetype {
  template <std::size_t Stride>
  static std::size_t Begin(const SegmentedTopology& /*rows*/) {
    return 0;
  }
  template <std::size_t Stride>
  static std::size_t End(const SegmentedTopology& /*rows*/) {
    return 0;
  }
};
static_assert(RangeLike<RangeArchetype>);
static_assert(!RangeLike<int>);

}  // namespace
