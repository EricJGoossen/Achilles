// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each row group against every real row of a second layout.

#pragma once

#include <cstddef>
#include <cstdint>

#include "policy/scan/base_scan.hpp"

namespace achilles::policy::scan {

// A RowTraversal's scan: pairs each row with every real row of the JointLayout
// a Step was given second, calling once per pair with that row as a third
// index (ArgIndex::kScene) -- a lidar against every body's shape, say, still
// reading its own link. Not batchable. Given no second argument, it does
// nothing.
// Example: using Scan = RowScan;
struct RowScan : BaseScan {
  static constexpr bool kBatchable = false;  // runs one row at a time

  // Calls once per real row of `scene`, padding skipped.
  //
  // Stride: 1.
  // Callable: callable as callable(group, source, scene_row).
  // Scene: a JointLayout.
  // callable: what's called.
  // group: the row visited.
  // source: its source index.
  // scene: the layout scanned against.
  // Example: RowScan::Visit<1>(invoke, rows, row, link, body_layout);
  template <
      size_t Stride,
      typename Callable,
      typename Rows,
      typename Scene,
      typename... Rest>
  static constexpr void Visit(
      const Callable& callable,
      const Rows& /*rows*/,
      size_t group,
      size_t source,
      const Scene& scene,
      const Rest&... /*rest*/
  ) {
    const size_t rows = scene.PaddedSize();
    for (size_t row = 0; row < rows; ++row) {
      if (!scene.IsPadding(row)) {
        callable(group, source, row);
      }
    }
  }
  // Given no scene, nothing to pair against: calls nothing.
  //
  // Stride: 1.
  // Example: RowScan::Visit<1>(invoke, rows, row, link);
  template <size_t Stride, typename Callable, typename Rows>
  static constexpr void Visit(
      const Callable& /*callable*/,
      const Rows& /*rows*/,
      size_t /*group*/,
      size_t /*source*/
  ) {}

  // Whether there's a scene to scan.
  //
  // Scene: a JointLayout.
  // scene: the layout scanned against.
  // Returns: whether it has rows.
  // Example: if (RowScan::HasWork(body_layout)) { ... }
  template <typename Scene, typename... Rest>
  static constexpr bool HasWork(const Scene& scene, const Rest&... /*rest*/) {
    return scene.PaddedSize() > 0;
  }
  // Given no scene, no work.
  static constexpr bool HasWork() { return false; }
};
static_assert(ScanLike<RowScan>);

}  // namespace achilles::policy::scan
