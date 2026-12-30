// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every source derives from, and SourceLike.

#pragma once

#include <concepts>
#include <cstddef>
#include <type_traits>

namespace achilles::policy::source {

// Guarantees S answers what a traversal asks a source: whether it can run
// batched, Of(rows,
// group) for each group's source index, and InitRow(rows) for where an op's
// Initialize runs.
template <typename S>
concept SourceLike = std::is_empty_v<S> && requires {
  { S::kBatchable } -> std::convertible_to<bool>;
};

// What every source derives from: Initialize at row 0, the base row, unless
// the source says otherwise. Never used polymorphically.
// Example: struct SelfSource : BaseSource { ... };
struct BaseSource {
  // Where an op's Initialize runs: row 0, the base row, by default.
  //
  // Stride: rows per group.
  // Rows: a count or a topology.
  // Returns: 0.
  // Example: std::size_t base = Source::InitRow<8>(rows);
  template <size_t Stride, typename Rows>
  static constexpr size_t InitRow(const Rows& /*rows*/) {
    return 0;
  }
};

}  // namespace achilles::policy::source
