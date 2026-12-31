// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every layout policy derives from, and the layout concepts.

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

#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::layout {

// What every layout policy derives from: the leaf access an Assembler
// (engine/assembly/assembler.hpp) needs, so it never assumes a memory shape.
// `element` is one instance's address in leaf 0; `stride` is StrideBytes.
// Never used polymorphically.
// Example: struct PlanarLayout : BaseLayout { ... };
struct BaseLayout {
  // -- Leaf access: everything an Assembler (engine/assembly/assembler.hpp)
  // needs to reach its leaves, so it never assumes a memory shape itself.
  // `element` is one instance's address in leaf 0 (the field's base plus that
  // instance's ElementStrideBytes step); `stride` is StrideBytes.

  // Leaf `leaf` of the instance at `element`: its own planar array, `leaf`
  // strides further on.
  //
  // element: the instance's address in leaf 0.
  // leaf: which leaf.
  // stride: StrideBytes.
  // Returns: the leaf's address.
  // Example: const std::byte* y = Layout::LeafAt(element, 1, stride);
  static constexpr const std::byte* LeafAt(
      const std::byte* element, std::size_t leaf, std::size_t stride
  ) {
    return element + (leaf * stride);
  }
  // The same, writable.
  //
  // element: the instance's address in leaf 0.
  // leaf: which leaf.
  // stride: StrideBytes.
  // Returns: the leaf's address.
  // Example: std::byte* y = Layout::LeafAt(element, 1, stride);
  static constexpr std::byte* LeafAt(
      std::byte* element, std::size_t leaf, std::size_t stride
  ) {
    return element + (leaf * stride);
  }

  // One leaf as TargetScalar: a plain Leaf, or -- the lanes of a leaf being
  // consecutive -- an aligned load of a batch of them.
  //
  // TargetScalar: the scalar or batch to read.
  // Leaf: the leaf's stored type.
  // leaf: its address.
  // Returns: the value.
  // Example: auto x = Layout::LoadLeaf<Batch, float>(leaf);
  template <typename TargetScalar, typename Leaf>
  static TargetScalar LoadLeaf(const std::byte* leaf) {
    return util::SimdLoad<TargetScalar>(std::bit_cast<const Leaf*>(leaf), 0);
  }

  // The one Leaf at `leaf`, in every lane of TargetScalar.
  //
  // TargetScalar: the scalar or batch to fill.
  // Leaf: the leaf's stored type.
  // leaf: its address.
  // Returns: the value, broadcast.
  // Example: auto g = Layout::BroadcastLeaf<Batch, float>(leaf);
  template <typename TargetScalar, typename Leaf>
  static TargetScalar BroadcastLeaf(const std::byte* leaf) {
    return util::SimdBroadcast<TargetScalar>(std::bit_cast<const Leaf*>(leaf));
  }

  // Stores one leaf, a scalar or a batch of consecutive lanes.
  //
  // Leaf: the leaf's stored type.
  // ValueT: the scalar or batch written.
  // leaf: (out) its address.
  // value: the value.
  // Example: Layout::StoreLeaf<float>(leaf, x);
  template <typename Leaf, typename ValueT>
  static void StoreLeaf(std::byte* leaf, const ValueT& value) {
    util::SimdStore(std::bit_cast<Leaf*>(leaf), 0, value);
  }

  // The one Leaf at `leaf` += the sum of value's lanes named in `lanes`: a
  // reduction.
  //
  // Leaf: the leaf's stored type.
  // ValueT: the scalar or batch added.
  // leaf: (out) its address.
  // value: the value.
  // lanes: which lanes are summed, bit i for lane i.
  // Example: Layout::AccumulateLeaf<float>(leaf, contributions, lanes);
  template <typename Leaf, typename ValueT>
  static void AccumulateLeaf(
      std::byte* leaf, const ValueT& value, std::uint64_t lanes
  ) {
    util::SimdAccumulate(std::bit_cast<Leaf*>(leaf), value, lanes);
  }
};

// The RowTable of a layout that needs none (PlanarLayout::RowTable).
// Example: PlanarLayout::RowOffset<A, T>(row, NoRowTable{});
struct NoRowTable {};

// Detects a layout placing rows from a segment table (SegmentedLayout).
template <typename L>
concept SegmentedLayoutLike = requires {
  { L::kSegmented } -> std::convertible_to<bool>;
} && L::kSegmented;

// Guarantees P is a layout policy: an empty type. Kept thin on purpose: the
// real per-Assembler checks happen where SimAllocator instantiates
// BlockBytes<A>() for a concrete A, so a malformed policy fails naming it.
template <typename P>
concept LayoutPolicyLike = std::is_empty_v<P>;

}  // namespace achilles::policy::layout
