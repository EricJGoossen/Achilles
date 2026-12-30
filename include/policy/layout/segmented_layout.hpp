// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A field whose rows sit in segments, each holding its own record type.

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

#include "policy/layout/planar_layout.hpp"
#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::layout {

namespace detail {

// A record list's sizes and alignments, for SegmentedLayout's table.
// Example: detail::RecordList<A::Records>::kSizes[k]
template <typename List>
struct RecordList;

// The sizes and alignments of records Rs..., in order.
template <typename... Rs>
struct RecordList<util::TypeList<Rs...>> {
  static constexpr std::size_t kCount = sizeof...(Rs);  // record types
  static constexpr std::array<std::size_t, kCount> kSizes = {sizeof(Rs)...
  };  // bytes
  // Each record's alignment.
  static constexpr std::array<std::size_t, kCount> kAlignments = {alignof(Rs)...
  };
  static constexpr std::size_t kMaxAlignment =
      std::max({alignof(Rs)...});  // the largest
};

}  // namespace detail

// One record per row, of a different type per segment of the field's ordering:
// segment k (domain::topology::SegmentedTopology) holds A::Records' k-th type,
// packed at its own size, so a list mixing small and large records takes what
// each row needs. Its RowTable, held by value, is each segment's first row,
// then each one's byte offset, then the block's total. Padding rows take no
// space. A record is one leaf, read and written whole.
// Example: using Layout = SegmentedLayout;
struct SegmentedLayout : PlanarLayout {
  static constexpr bool kSegmented = true;  // places rows by segment

  // The segment table a View holds: K first rows, K offsets, the total.
  template <typename A>
  using RowTable = std::array<
      std::size_t,
      (2 * detail::RecordList<typename A::Records>::kCount) + 1>;

  // Records have no lanes.
  //
  // A: the field's Assembler.
  // Returns: 1.
  // Example: SegmentedLayout::LaneCount<A>();
  template <typename A>
  static constexpr std::size_t LaneCount() {
    return 1;
  }

  // The block's alignment: its most-aligned record's.
  //
  // A: the field's Assembler.
  // Returns: the largest alignof of A::Records.
  // Example: arena.Allocate(bytes, SegmentedLayout::Alignment<A>());
  template <typename A>
  static constexpr std::size_t Alignment() {
    return detail::RecordList<typename A::Records>::kMaxAlignment;
  }

  // One leaf per record: no sub-arrays to step between.
  //
  // A: the field's Assembler.
  // Returns: 0.
  // Example: SegmentedLayout::StrideBytes<A>(rows);
  template <typename A>
  static constexpr std::size_t StrideBytes(std::size_t /*padded_instances*/) {
    return 0;
  }

  // Builds the segment table from the ordering's segment boundaries: each
  // segment's first row, its byte offset aligned for its record, then the
  // total, rounded so a double-buffered field's second half starts aligned too.
  //
  // A: the field's Assembler.
  // boundaries: segment k is rows [boundaries[k], boundaries[k + 1]).
  // Returns: [first_0 .. first_{K-1}, offset_0 .. offset_{K-1}, total].
  // Requires: one segment per record type.
  // Example: auto table = SegmentedLayout::Segments<A>(offsets);
  template <typename A>
  static std::vector<std::size_t> Segments(
      std::span<const std::size_t> boundaries
  ) {
    using List = detail::RecordList<typename A::Records>;
    constexpr std::size_t kCount = List::kCount;
    assert(
        boundaries.size() == kCount + 1 &&
        "SegmentedLayout: the field's ordering must have one segment per "
        "record type."
    );
    std::vector<std::size_t> table((2 * kCount) + 1);
    std::size_t offset = 0;
    for (std::size_t k = 0; k < kCount; ++k) {
      offset = RoundUp(offset, List::kAlignments[k]);
      table[k] = boundaries[k];
      table[kCount + k] = offset;
      offset += (boundaries[k + 1] - boundaries[k]) * List::kSizes[k];
    }
    // So a double-buffered field's second half starts aligned too.
    table[2 * kCount] = RoundUp(offset, List::kMaxAlignment);
    return table;
  }

  // The segment table, as the fixed-size RowTable a View holds.
  //
  // A: the field's Assembler.
  // segments: Segments' table.
  // Returns: the RowTable.
  // Example: auto table = SegmentedLayout::RowTableOf<A>(segments);
  template <typename A>
  static RowTable<A> RowTableOf(const std::vector<std::size_t>& segments) {
    RowTable<A> table{};
    std::ranges::copy(segments, table.begin());
    return table;
  }

  // Per segment k, the address row 0 would have if all of segment k started
  // there: field0 + offset_k - first_k * sizeof(R_k), as an integer since it
  // can point before the block. A row's address is then one step from a base,
  // exactly a planar field's arithmetic.
  template <typename A>
  using CursorTable = std::
      array<std::uintptr_t, detail::RecordList<typename A::Records>::kCount>;

  // A cursor's per-segment bases.
  //
  // A: the field's Assembler.
  // field0: the field's base.
  // segments: its RowTable.
  // Returns: each segment's base.
  // Example: auto bases = SegmentedLayout::CursorTableOf<A>(field0, table);
  template <typename A>
  static CursorTable<A> CursorTableOf(
      std::byte* field0, const RowTable<A>& segments
  ) {
    using List = detail::RecordList<typename A::Records>;
    CursorTable<A> bases{};
    const auto base = std::bit_cast<std::uintptr_t>(field0);
    for (std::size_t k = 0; k < List::kCount; ++k) {
      bases[k] =
          base + segments[List::kCount + k] - (segments[k] * List::kSizes[k]);
    }
    return bases;
  }

  // The address of `row`, a T, from T's segment's base.
  //
  // A: the field's Assembler.
  // T: the row's record type.
  // bases: CursorTableOf's bases.
  // row: the row, in T's segment.
  // Returns: its address.
  // Example: auto* lidar = SegmentedLayout::CursorElement<A, Lidar>(f, b, row);
  template <typename A, typename T>
  static std::byte* CursorElement(
      std::byte* /*field0*/, const CursorTable<A>& bases, std::size_t row
  ) {
    return std::bit_cast<std::byte*>(
        bases[util::kIndexOfV<T, typename A::Records>] + (row * sizeof(T))
    );
  }

  // The byte offset of `row`, a T, within the block.
  //
  // A: the field's Assembler.
  // T: the row's record type.
  // row: the row, in T's segment.
  // segments: the RowTable.
  // Returns: offset_k + (row - first_k) * sizeof(T).
  // Example: SegmentedLayout::RowOffset<A, Encoder>(row, table);
  template <typename A, typename T>
  static std::size_t RowOffset(std::size_t row, const RowTable<A>& segments) {
    constexpr std::size_t kCount =
        detail::RecordList<typename A::Records>::kCount;
    constexpr std::size_t kSegment = util::kIndexOfV<T, typename A::Records>;
    return segments[kCount + kSegment] +
           ((row - segments[kSegment]) * sizeof(T));
  }

  // The block's bytes: the table's total.
  //
  // A: the field's Assembler.
  // segments: the RowTable.
  // Returns: the total.
  // Example: SegmentedLayout::BlockBytes<A>(rows, table);
  template <typename A>
  static std::size_t BlockBytes(
      std::size_t /*padded_instances*/, const RowTable<A>& segments
  ) {
    return segments[2 * detail::RecordList<typename A::Records>::kCount];
  }

 private:
  // `value` rounded up to a multiple of `to`.
  //
  // value: the value.
  // to: the multiple.
  // Returns: the rounded value.
  // Example: offset = RoundUp(offset, alignof(R));
  static constexpr std::size_t RoundUp(std::size_t value, std::size_t to) {
    return (value + to - 1) / to * to;
  }
};

static_assert(LayoutPolicyLike<SegmentedLayout>);
static_assert(SegmentedLayoutLike<SegmentedLayout>);

}  // namespace achilles::policy::layout
