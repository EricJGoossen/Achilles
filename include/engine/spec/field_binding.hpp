// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One field's resolved policies and assembler, as a view holds them.

#pragma once

#include <array>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "engine/assembly/assembler.hpp"
#include "engine/binding.hpp"
#include "engine/memory/buffered_scalar.hpp"
#include "engine/spec/field_contract.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/indexing/global_indexing.hpp"
#include "policy/indexing/group_indexing.hpp"
#include "policy/indexing/row_indexing.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::spec {

// One field's layout, assembler, index space, buffering and ordering,
// bundled: a View's fields differ per field, and independent packs can't be
// zipped by index. ViewFactory builds these from Traits; the defaults are
// the ones engine::FieldIndexingT, FieldBufferingT and FieldOrderingT
// resolve. The ordering says which row count sizes the field's block.
// Example: FieldBinding<PlanarLayout, Vector3Assembler<float>>
template <
    policy::layout::LayoutPolicyLike PolicyT,
    assembly::AssemblerLike AssemblerT,
    policy::indexing::IndexingPolicyLike IndexingT =
        policy::indexing::RowIndexing,
    policy::buffering::BufferingPolicyLike BufferingT =
        policy::buffering::SingleBuffering,
    typename OrderingT = policy::ordering::LinearOrdering>
  requires assembly::AssemblerFitsLayoutLike<AssemblerT, PolicyT>
struct FieldBinding {
  using Layout = PolicyT;        // how its rows sit in memory
  using Assembler = AssemblerT;  // what a row is
  using Indexing = IndexingT;    // which index an argument reads
  using Buffering = BufferingT;  // how many blocks, and which is read
  using Ordering = OrderingT;    // which rows exist
};

// Guarantees T binds a field: a layout, an assembler fitting it, an index
// space, a buffering and an ordering.
template <typename T>
concept FieldBindingLike =
    requires {
      typename T::Layout;
      typename T::Assembler;
      typename T::Indexing;
      typename T::Buffering;
      typename T::Ordering;
    } && policy::layout::LayoutPolicyLike<typename T::Layout> &&
    assembly::
        AssemblerFitsLayoutLike<typename T::Assembler, typename T::Layout> &&
    policy::indexing::IndexingPolicyLike<typename T::Indexing> &&
    policy::buffering::BufferingPolicyLike<typename T::Buffering>;

}  // namespace achilles::engine::spec
