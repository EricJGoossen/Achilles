// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Each field's rows laid out one after another, a fixed stride apart.

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <vector>
#include <xsimd/xsimd.hpp>

#include "policy/layout/base_layout.hpp"
#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::layout {

// Each field's leaves stored as planar arrays (SoA), one after another, a
// fixed stride apart: the one home for per-field SIMD sizing math, so the
// View and allocator never compute it themselves. A non-planar style would be
// a sibling struct with this same surface; View has no notion of "the" layout.
// Example: using Layout = PlanarLayout;
struct PlanarLayout : BaseLayout {
  // Whether a batched value can be handed out in place. Not here: its leaves
  // sit a stride apart, never as the value object (see BlockedLayout).
  static constexpr bool kInPlaceBatches = false;

  // How many lanes A's scalar batches at: not assumed equal across fields, so
  // the ordering pads to the widest over every hosted field.
  //
  // A: the field's Assembler.
  // Returns: xsimd::batch<A::ScalarType>::size.
  // Example: constexpr std::size_t kLanes = PlanarLayout::LaneCount<A>();
  template <typename A>
    requires std::is_arithmetic_v<typename A::ScalarType>
  static constexpr std::size_t LaneCount() {
    return xsimd::batch<typename A::ScalarType>::size;
  }
  // A field whose leaf is a whole record (LeafAssembler<R>) has no lanes.
  //
  // A: the field's Assembler.
  // Returns: 1.
  // Example: PlanarLayout::LaneCount<LeafAssembler<Lidar>>();
  template <typename A>
  static constexpr std::size_t LaneCount() {
    return 1;
  }

  // The alignment every leaf array starts at: a batch's.
  //
  // A: the field's Assembler.
  // Returns: alignof(xsimd::batch<A::ScalarType>).
  // Example: arena.Allocate(bytes, PlanarLayout::Alignment<A>());
  template <typename A>
    requires std::is_arithmetic_v<typename A::ScalarType>
  static constexpr std::size_t Alignment() {
    return alignof(xsimd::batch<typename A::ScalarType>);
  }
  // A record field's alignment: its record's.
  //
  // A: the field's Assembler.
  // Returns: alignof(A::ScalarType).
  // Example: arena.Allocate(bytes, PlanarLayout::Alignment<A>());
  template <typename A>
  static constexpr std::size_t Alignment() {
    return alignof(typename A::ScalarType);
  }

  // The per-instance byte step within one leaf's array: one leaf element, since
  // each leaf is a contiguous run.
  //
  // A: the field's Assembler.
  // Returns: sizeof(A::ScalarType).
  // Example: std::byte* row = base + i * PlanarLayout::ElementStrideBytes<A>();
  template <typename A>
  static constexpr std::size_t ElementStrideBytes() {
    return sizeof(typename A::ScalarType);
  }

  // The byte distance between a field's leaf arrays (x, y, z of a Vector3),
  // rounded up so every one starts batch-aligned.
  //
  // A: the field's Assembler.
  // padded_instances: the field's rows.
  // Returns: the stride, in bytes.
  // Example: std::size_t stride = PlanarLayout::StrideBytes<A>(rows);
  template <typename A>
  static constexpr std::size_t StrideBytes(std::size_t padded_instances) {
    std::size_t alignment = Alignment<A>();
    std::size_t raw_bytes = padded_instances * sizeof(typename A::ScalarType);
    return (raw_bytes + alignment - 1) / alignment * alignment;
  }

  // A field's block: one leaf array of StrideBytes per leaf.
  //
  // A: the field's Assembler.
  // padded_instances: the field's rows.
  // Returns: the block's bytes.
  // Example: std::size_t bytes = PlanarLayout::BlockBytes<A>(rows);
  template <typename A>
  static constexpr std::size_t BlockBytes(std::size_t padded_instances) {
    return StrideBytes<A>(padded_instances) * A::kNumFields;
  }

  // Whether a row count is a whole number of lane groups, as the ordering
  // guarantees -- or View's batch count would drop a partial tail.
  //
  // A: the field's Assembler.
  // padded_instances: the field's rows.
  // Returns: whether it's a multiple of LaneCount<A>().
  // Example: static_assert(PlanarLayout::IsLaneMultiple<A>(16));
  template <typename A>
  static constexpr bool IsLaneMultiple(std::size_t padded_instances) {
    return padded_instances % LaneCount<A>() == 0;
  }

  // What a View holds to place a field's rows: nothing, for a planar field
  // whose rows are one fixed stride apart.
  template <typename A>
  using RowTable = NoRowTable;

  // The segment table SimAllocator builds: none, for a planar field.
  //
  // A: the field's Assembler.
  // Returns: empty.
  // Example: auto table = PlanarLayout::Segments<A>(boundaries);
  template <typename A>
  static std::vector<std::size_t> Segments(
      std::span<const std::size_t> /*boundaries*/
  ) {
    return {};
  }

  // The RowTable a View holds: none.
  //
  // A: the field's Assembler.
  // Returns: NoRowTable.
  // Example: auto table = PlanarLayout::RowTableOf<A>({});
  template <typename A>
  static RowTable<A> RowTableOf(const std::vector<std::size_t>& /*segments*/) {
    return {};
  }

  // The byte offset of `row` within one block.
  //
  // A: the field's Assembler.
  // T: the type it's read as.
  // row: the row.
  // Returns: row * ElementStrideBytes<A>().
  // Example: std::size_t offset = PlanarLayout::RowOffset<A, float>(row, {});
  template <typename A, typename T>
  static constexpr std::size_t RowOffset(
      std::size_t row, NoRowTable /*table*/
  ) {
    return row * ElementStrideBytes<A>();
  }

  // A field's block, given its (empty) RowTable.
  //
  // A: the field's Assembler.
  // padded_instances: the field's rows.
  // Returns: BlockBytes<A>(padded_instances).
  // Example: PlanarLayout::BlockBytes<A>(rows, NoRowTable{});
  template <typename A>
  static constexpr std::size_t BlockBytes(
      std::size_t padded_instances, NoRowTable /*table*/
  ) {
    return BlockBytes<A>(padded_instances);
  }

  // What a View's cursor precomputes once per pass, so a row's address is one
  // step from a base: nothing, for a planar field.
  template <typename A>
  using CursorTable = NoRowTable;

  // A cursor's precomputed table: none.
  //
  // A: the field's Assembler.
  // Returns: NoRowTable.
  // Example: auto bases = PlanarLayout::CursorTableOf<A>(field0, {});
  template <typename A>
  static CursorTable<A> CursorTableOf(
      std::byte* /*field0*/, NoRowTable /*table*/
  ) {
    return {};
  }

  // The address of `row`, read as T.
  //
  // A: the field's Assembler.
  // T: the type it's read as.
  // field0: the field's base.
  // row: the row.
  // Returns: the row's address.
  // Example: std::byte* p = PlanarLayout::CursorElement<A, T>(field0, {}, row);
  template <typename A, typename T>
  static std::byte* CursorElement(
      std::byte* field0, const CursorTable<A>& /*table*/, std::size_t row
  ) {
    return field0 + RowOffset<A, T>(row, NoRowTable{});
  }
};

static_assert(LayoutPolicyLike<PlanarLayout>);

}  // namespace achilles::policy::layout
