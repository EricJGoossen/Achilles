// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A field's rows a lane group at a time, so a group is its batched value.

#pragma once

#include <cstddef>

#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"

namespace achilles::policy::layout {

// PlanarLayout's leaves, a lane group at a time: group g is one run of every
// leaf's LaneCount lanes, leaf after leaf. A batched value therefore sits in
// memory as the value object itself does (a Matrix6x6 of batches is its 36
// batches back to back), so a View hands it to an Op in place instead of
// gathering 36 planes into a copy and scattering it back. Meant for large
// batched fields whose value type is its leaves in order, like matrices and
// inertia operators. Scalar access still works: one row's leaves are
// LaneCount scalars apart.
// Example: using Layout = BlockedLayout;
struct BlockedLayout : PlanarLayout {
  // Whether a batched value can be handed out in place.
  static constexpr bool kInPlaceBatches = true;

  // The byte distance between one row's consecutive leaves: one lane group of
  // a leaf, whatever the row count.
  //
  // A: the field's Assembler.
  // Returns: the distance, in bytes.
  // Example: std::size_t stride = BlockedLayout::StrideBytes<A>(rows);
  template <typename A>
  static constexpr std::size_t StrideBytes(std::size_t /*padded_instances*/) {
    return LaneCount<A>() * sizeof(typename A::ScalarType);
  }

  // The field's whole block, with nothing between its leaves.
  //
  // A: the field's Assembler.
  // padded_instances: its rows, a multiple of LaneCount.
  // Returns: the bytes.
  // Example: std::size_t bytes = BlockedLayout::BlockBytes<A>(rows);
  template <typename A>
  static constexpr std::size_t BlockBytes(std::size_t padded_instances) {
    return padded_instances * A::kNumFields * sizeof(typename A::ScalarType);
  }
  // The same, given the table every layout is asked with.
  //
  // A: the field's Assembler.
  // padded_instances: its rows, a multiple of LaneCount.
  // Returns: the bytes.
  // Example: BlockedLayout::BlockBytes<A>(rows, NoRowTable{});
  template <typename A>
  static constexpr std::size_t BlockBytes(
      std::size_t padded_instances, NoRowTable /*table*/
  ) {
    return BlockBytes<A>(padded_instances);
  }

  // Row `row`'s leaf 0: its lane group's run, then its lane within it.
  //
  // A: the field's Assembler.
  // T: the scalar read, as every layout is asked with.
  // row: the row.
  // Returns: the offset from the block's start, in bytes.
  // Example: BlockedLayout::RowOffset<A, float>(row, NoRowTable{});
  template <typename A, typename T>
  static constexpr std::size_t RowOffset(
      std::size_t row, NoRowTable /*table*/
  ) {
    constexpr std::size_t kLanes = LaneCount<A>();
    constexpr std::size_t kScalar = sizeof(typename A::ScalarType);
    return ((row / kLanes) * kLanes * A::kNumFields * kScalar) +
           ((row % kLanes) * kScalar);
  }

  // Row `row`'s address, for a View's cursor.
  //
  // A: the field's Assembler.
  // T: the scalar read.
  // field0: the block's start.
  // row: the row.
  // Returns: the row's leaf 0.
  // Example: BlockedLayout::CursorElement<A, float>(field0, {}, row);
  template <typename A, typename T>
  static std::byte* CursorElement(
      std::byte* field0, const CursorTable<A>& /*table*/, std::size_t row
  ) {
    return field0 + RowOffset<A, T>(row, NoRowTable{});
  }
};

static_assert(LayoutPolicyLike<BlockedLayout>);

}  // namespace achilles::policy::layout
