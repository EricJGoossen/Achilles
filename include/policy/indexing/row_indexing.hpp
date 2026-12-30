// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One element per row: a field's default index space.

#pragma once

#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>

#include "domain/layout/joint_layout.hpp"
#include "policy/indexing/base_indexing.hpp"

namespace achilles::policy::indexing {

// One element per row: the default (engine::FieldIndexingT, binding.hpp). An
// argument reads whichever index its slot names, unchanged: the target group,
// a TreeTraversal's parent group, a LinearTraversal's own row again, or a
// PairTraversal's BroadcastIndex.
// Example: using Indexing = RowIndexing;
struct RowIndexing : BaseIndexing {
  // One element per row.
  static constexpr std::size_t Count(std::size_t rows) { return rows; }

  // The index the argument's slot names, unchanged.
  //
  // Slot: the argument's position in the indices.
  // Lanes: the load's width.
  // Indices: the traversal's tuple type.
  // indices: the traversal's tuple, target group first.
  // rows: the View's rows, unused.
  // Returns: indices' Slot-th entry: a group, a row or a BroadcastIndex.
  // Example: RowIndexing::Resolve<1, 8>(indices, rows);
  template <std::size_t Slot, std::size_t Lanes, typename Indices>
  static constexpr auto Resolve(const Indices& indices, std::size_t rows) {
    (void)rows;
    return std::get<Slot>(indices);
  }

  // Calls `write` for every padding row up to the layout's base row, then every
  // filler row past it. The base row itself is left alone: its algorithm's
  // Initialize seeds it with real state (gravity, world velocity), not a
  // neutral value.
  //
  // WriteElement: callable as write(row).
  // write: seeds one row.
  // layout: the field's ordering's layout.
  // rows: the View's rows.
  // Example: RowIndexing::SeedPadding([&](std::size_t r) {}, layout, rows);
  template <typename WriteElement>
  static void SeedPadding(
      const WriteElement& write,
      const domain::layout::JointLayout& layout,
      std::size_t rows
  ) {
    for (std::size_t sorted = 0; sorted < layout.PaddedSize(); ++sorted) {
      if (layout.IsPadding(sorted)) {
        write(sorted);
      }
    }
    for (std::size_t row = layout.BaseRowIndex() + 1; row < rows; ++row) {
      write(row);
    }
  }
};

static_assert(IndexingPolicyLike<RowIndexing>);

}  // namespace achilles::policy::indexing
