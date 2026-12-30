// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Every row group of the rows walked.

#pragma once

#include <cstddef>

#include "policy/range/base_range.hpp"

namespace achilles::policy::range {

namespace detail {

// How many raw rows a bare count is: itself.
//
// rows: the count.
// Returns: rows.
// Example: detail::RowCount(view.Size())
constexpr size_t RowCount(size_t rows) { return rows; }

template <typename Rows>
  requires requires(const Rows& rows) { rows.Size(); }

// How many raw rows a topology holds: its Size().
//
// Rows: anything with Size().
// rows: the topology.
// Returns: rows.Size().
// Example: detail::RowCount(topology)
constexpr size_t RowCount(const Rows& rows) {
  return rows.Size();
}

}  // namespace detail

// Every row group a RowTraversal is given, [0, rows / Stride).
// Example: using Range = AllRange;
struct AllRange {
  // The first group walked.
  //
  // Stride: rows per group.
  // Rows: a count or a topology.
  // Returns: 0.
  // Example: AllRange::Begin<8>(topology);
  template <size_t Stride, typename Rows>
  static constexpr size_t Begin(const Rows& /*rows*/) {
    return 0;
  }
  // One past the last group walked.
  //
  // Stride: rows per group.
  // Rows: a count or a topology.
  // rows: what's walked.
  // Returns: the row count over Stride.
  // Example: AllRange::End<8>(topology);
  template <size_t Stride, typename Rows>
  static constexpr size_t End(const Rows& rows) {
    return detail::RowCount(rows) / Stride;
  }
};
static_assert(RangeLike<AllRange>);

}  // namespace achilles::policy::range
