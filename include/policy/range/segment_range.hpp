// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Only segment K's rows.

#pragma once

#include <cstddef>

#include "policy/range/base_range.hpp"

namespace achilles::policy::range {

// Only segment K of a segmented topology (one list of a ListOrdering), one row
// at a time, since a segment needn't start on a lane boundary.
// Example: using Range = SegmentRange<2>;
template <size_t K>
struct SegmentRange {
  // Segment K's first row.
  //
  // Stride: 1.
  // Rows: a SegmentedTopology.
  // rows: what's walked.
  // Returns: its first row.
  // Example: SegmentRange<2>::Begin<1>(lists);
  template <size_t Stride, typename Rows>
    requires(Stride == 1)
  static constexpr size_t Begin(const Rows& rows) {
    return rows.SegmentBegin(K);
  }
  // One past segment K's last row.
  //
  // Stride: 1.
  // Rows: a SegmentedTopology.
  // rows: what's walked.
  // Returns: its end.
  // Example: SegmentRange<2>::End<1>(lists);
  template <size_t Stride, typename Rows>
    requires(Stride == 1)
  static constexpr size_t End(const Rows& rows) {
    return rows.SegmentEnd(K);
  }
};
static_assert(RangeLike<SegmentRange<0>>);

}  // namespace achilles::policy::range
