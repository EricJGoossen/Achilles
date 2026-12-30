// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row group on its own, paired against nothing.

#pragma once

#include <cstddef>
#include <cstdint>

#include "policy/scan/base_scan.hpp"

namespace achilles::policy::scan {

// A RowTraversal's plain visit: one call per row group, with its source.
// Example: using Scan = NoScan;
struct NoScan : BaseScan {
  static constexpr bool kBatchable = true;  // runs a lane group at a time

  // Calls once with the group and its source.
  //
  // Stride: rows per group.
  // Callable: callable as callable(group, source).
  // callable: what's called.
  // group: the group visited.
  // source: its source index.
  // Example: NoScan::Visit<8>(invoke, rows, group, source);
  template <
      size_t Stride,
      typename Callable,
      typename Rows,
      typename Source,
      typename... Rest>
  static constexpr void Visit(
      const Callable& callable,
      const Rows& /*rows*/,
      size_t group,
      const Source& source,
      const Rest&... /*rest*/
  ) {
    callable(group, source);
  }
};
static_assert(ScanLike<NoScan>);

}  // namespace achilles::policy::scan
