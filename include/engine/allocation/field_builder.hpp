// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Builds one field's block: carve, seed padding, populate, replicate.

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "domain/topology/pair_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "engine/algorithm.hpp"
#include "engine/allocation/allocation_maps.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/binding.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/memory/arena.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/step_contract.hpp"
#include "engine/view/view.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::allocation {

using domain::archetype::Archetype;

namespace detail {

// Sizes, carves, seeds, fills and replicates one field's block, from the
// field's own policies.
// Example: FieldBuilder<E, T, E::kPose>::Carve(arena, slots, rows, segments);
template <typename EnumT, template <EnumT> class Traits, EnumT F>
struct FieldBuilder {
  using FieldTraits = Traits<F>;
  using FieldAssembler = typename FieldTraits::Assembler;
  using FieldLayout = engine::FieldLayoutT<EnumT, Traits, F>;
  using FieldOrdering = engine::FieldOrderingT<EnumT, Traits, F>;
  using FieldIndexing = engine::FieldIndexingT<EnumT, Traits, F>;
  using FieldBuffering = engine::FieldBufferingT<EnumT, Traits, F>;

  static constexpr std::size_t LaneCount() {
    return FieldLayout::template LaneCount<FieldAssembler>();
  }
  static constexpr std::size_t Alignment() {
    return FieldLayout::template Alignment<FieldAssembler>();
  }
  // Rows this field's block is sized by: its ordering's
  // (OrderingPlan::ViewInstanceCount), shared by every field of that ordering.
  //
  // plans: every ordering's plan.
  // Returns: the row count.
  // Example: auto rows = FieldBuilder<E, T, F>::RowCountFor(plans);
  static std::size_t RowCountFor(const PlanMap& plans) {
    return plans.at(engine::SlotId<FieldOrdering>()).ViewInstanceCount();
  }

  // Elements this field's block holds for `row_count` rows: row_count for a
  // row-indexed field, otherwise its indexing's count. Every size below is
  // taken over this.
  //
  // row_count: the rows.
  // Returns: the element count.
  // Example: Elements(64)
  static constexpr std::size_t Elements(std::size_t row_count) {
    return FieldIndexing::Count(row_count);
  }
  // Bytes one copy of this field's block takes.
  //
  // row_count: the rows.
  // segments: the segment table, or empty.
  // Returns: the byte count.
  // Example: BlockBytes(rows, segments)
  static std::size_t BlockBytes(
      std::size_t row_count, const std::vector<std::size_t>& segments
  ) {
    return FieldLayout::template BlockBytes<FieldAssembler>(
        Elements(row_count), RowTableOf(segments)
    );
  }
  // Bytes Carve allocates: every copy the field's buffering keeps (one if
  // single-buffered). SeedPadding and Populate fill the first; Replicate copies
  // it to the rest.
  //
  // row_count: the rows.
  // segments: the segment table, or empty.
  // Returns: the byte count.
  // Example: RegionBytes(rows, segments)
  static std::size_t RegionBytes(
      std::size_t row_count, const std::vector<std::size_t>& segments
  ) {
    return BlockBytes(row_count, segments) * FieldBuffering::kBlockCount;
  }

  // The RowTable a View over this field holds: a segmented field's segment
  // table, nothing for a planar one.
  //
  // segments: the segment table, or empty.
  // Returns: the table.
  // Example: RowTableOf(segments)
  static auto RowTableOf(const std::vector<std::size_t>& segments) {
    return FieldLayout::template RowTableOf<FieldAssembler>(segments);
  }

  // This field's entry in a View's RowTables (view::detail::RowTableSlot).
  //
  // I: the field's index.
  // segments: the segment table, or empty.
  // Returns: the entry.
  // Example: RowSlot<0>(segments)
  template <std::size_t I>
  static auto RowSlot(const std::vector<std::size_t>& segments) {
    using Table = decltype(RowTableOf(segments));
    return RowSlot<I, Table>(segments);
  }
  // An empty table's entry.
  //
  // I: the field's index.
  // Table: the table type.
  // Returns: the entry.
  // Example: RowSlot<0, NoRowTable>(segments)
  template <std::size_t I, typename Table>
    requires std::is_empty_v<Table>
  static view::detail::RowTableSlot<I, Table> RowSlot(
      const std::vector<std::size_t>& /*segments*/
  ) {
    return {};
  }
  // A real table's entry.
  //
  // I: the field's index.
  // Table: the table type.
  // segments: the segment table.
  // Returns: the entry.
  // Example: RowSlot<0, SegmentTable>(segments)
  template <std::size_t I, typename Table>
    requires(!std::is_empty_v<Table>)
  static view::detail::RowTableSlot<I, Table> RowSlot(
      const std::vector<std::size_t>& segments
  ) {
    return {RowTableOf(segments)};
  }

  // This field's row order: its ordering's plan, so every field of that
  // ordering shares it, and fields of different orderings never do.
  //
  // plans: every ordering's plan.
  // Returns: the order.
  // Example: auto rows = RowsFor(plans);
  static domain::layout::JointLayout RowsFor(const PlanMap& plans) {
    return plans.at(engine::SlotId<FieldOrdering>()).Layout();
  }

  // The table this field's layout places rows from, cut at its plan's instance
  // offsets (policy::layout::SegmentedLayout); empty for any other layout.
  //
  // plans: every ordering's plan.
  // Returns: the table.
  // Example: auto segments = SegmentsFor(plans);
  static std::vector<std::size_t> SegmentsFor(const PlanMap& plans) {
    return FieldLayout::template Segments<FieldAssembler>(
        plans.at(engine::SlotId<FieldOrdering>()).Layout().InstanceOffsets()
    );
  }

  // A zeroed block, or null for an empty one (a segmented field with no rows):
  // the arena never hands out zero bytes.
  //
  // arena: the arena.
  // bytes: the size, in bytes.
  // alignment: the alignment, in bytes.
  // Returns: the block, or nullptr.
  // Example: AllocateZeroed(arena, bytes, 64)
  static std::byte* AllocateZeroed(
      memory::Arena& arena, std::size_t bytes, std::size_t alignment
  ) {
    if (bytes == 0) {
      return nullptr;
    }
    std::byte* base = arena.Allocate(bytes, alignment);
    arena.ZeroFill(base, bytes);
    return base;
  }

  // Carves this field's block, or reuses a shared slot an earlier Algorithm
  // carved. A reused slot must match exactly in shape and policies.
  //
  // arena: the arena.
  // slots: (out) every shared slot carved; this field's is added.
  // row_count: the rows.
  // segments: the segment table, or empty.
  // Returns: the block.
  // Requires: a reused slot matches this field's shape and policies.
  // Example: auto* base = Carve(arena, slots, rows, segments);
  static std::byte* Carve(
      memory::Arena& arena,
      SlotMap& slots,
      std::size_t row_count,
      const std::vector<std::size_t>& segments
  ) {
    std::size_t bytes = RegionBytes(row_count, segments);
    std::size_t alignment = Alignment();
    std::size_t lanes = LaneCount();
    const void* ordering_id = engine::SlotId<FieldOrdering>();
    const void* indexing_id = engine::SlotId<FieldIndexing>();
    const void* buffering_id =
        engine::SlotId<policy::buffering::BufferStorageT<FieldBuffering>>();

    if constexpr (engine::FieldHasSlot<EnumT, Traits, F>) {
      using Tag = typename FieldTraits::SharedAs;
      const void* id = engine::SlotId<Tag>();
      auto it = slots.find(id);
      if (it != slots.end()) {
        const SlotRecord& rec = it->second;
        assert(
            rec.block_bytes == bytes && rec.alignment == alignment &&
            rec.lane_count == lanes && rec.ordering_id == ordering_id &&
            rec.indexing_id == indexing_id &&
            rec.buffering_id == buffering_id &&
            "Two algorithms name the same SharedAs tag with incompatible "
            "field shapes (bytes/alignment/lane count/ordering/indexing/"
            "buffering) -- "
            "sharing "
            "an array two algorithms disagree about the layout of is "
            "unsound."
        );
        return rec.base;
      }
      std::byte* base = AllocateZeroed(arena, bytes, alignment);
      slots.emplace(
          id,
          SlotRecord{
              base,
              bytes,
              alignment,
              lanes,
              ordering_id,
              indexing_id,
              buffering_id
          }
      );
      return base;
    } else {
      std::byte* base = AllocateZeroed(arena, bytes, alignment);
      return base;
    }
  }

  // Writes the Assembler's PaddingSeed() into every element of the block not
  // belonging to a real (instance, joint) under this field's row order. Which
  // those are is the indexing's call; every ordering can produce padding rows,
  // so every field is seeded.
  //
  // base: the block.
  // row_count: the rows.
  // rows: this field's row order.
  // Example: SeedPadding(base, row_count, RowsFor(plans));
  static void SeedPadding(
      std::byte* base,
      std::size_t row_count,
      const domain::layout::JointLayout& rows
  )
    requires(!policy::layout::SegmentedLayoutLike<FieldLayout>)
  {
    using ScalarType = typename FieldAssembler::ScalarType;
    const assembly::AssembledT<FieldAssembler> seed =
        FieldAssembler::PaddingSeed();
    const std::size_t stride =
        FieldLayout::template StrideBytes<FieldAssembler>(Elements(row_count));
    auto write_element = [&](std::size_t element) {
      std::byte* element_ptr =
          base + FieldLayout::template RowOffset<FieldAssembler, ScalarType>(
                     element, policy::layout::NoRowTable{}
                 );
      FieldAssembler::template Write<ScalarType, FieldLayout>(
          element_ptr, stride, seed
      );
    };

    FieldIndexing::SeedPadding(write_element, rows, row_count);
  }

  // A segmented field's padding rows take no space: nothing to seed.
  //
  // Example: SeedPadding(base, row_count, rows);
  static void SeedPadding(
      std::byte* /*base*/,
      std::size_t /*row_count*/,
      const domain::layout::JointLayout& /*rows*/
  )
    requires policy::layout::SegmentedLayoutLike<FieldLayout>
  {}

  // Copies the archetypes' field named Traits<F>::kName into this field's rows;
  // a no-op for a field with no kName. Writes each leaf straight to
  // FieldLayout::LeafAt, since JointField gives leaves in the Assembler's
  // order, and no domain value can be built generically from them.
  //
  // base: the block.
  // row_count: the rows.
  // rows: this field's row order.
  // archetypes: the loaded archetypes.
  // Requires: each archetype field has the Assembler's leaf count.
  // Example: Populate(base, row_count, rows, archetypes);
  static void Populate(
      std::byte* base,
      std::size_t row_count,
      const domain::layout::JointLayout& rows,
      const domain::archetype::ArchetypeSet& archetypes
  ) {
    if constexpr (engine::FieldHasName<EnumT, Traits, F>) {
      static_assert(
          std::is_same_v<FieldIndexing, policy::indexing::RowIndexing>,
          "SimAllocator: a field with a kName must be row-indexed -- "
          "archetype data supplies one value per (instance, joint), and "
          "there's no row of any other index space to copy it into."
      );
      constexpr std::string_view kFieldName = Traits<F>::kName;
      constexpr std::size_t kLeafCount = FieldAssembler::kNumFields;
      using ScalarType = typename FieldAssembler::ScalarType;
      const std::size_t stride =
          FieldLayout::template StrideBytes<FieldAssembler>(row_count);
      archetypes.ForEachField(
          kFieldName,
          [&](const domain::layout::JointField& field,
              std::size_t first_instance,
              std::size_t instance_count,
              std::size_t joint_count) {
            assert(
                field.scalars_per_leaf == kLeafCount &&
                "SimAllocator: an archetype field's scalar count doesn't match "
                "the bound Assembler's own leaf count -- the archetype data "
                "and "
                "the Algorithm it's being populated against disagree about "
                "this field's shape."
            );

            for (std::size_t i = 0; i < instance_count; ++i) {
              for (std::size_t j = 0; j < joint_count; ++j) {
                std::size_t sorted_row = rows.ToSorted(first_instance + i, j);
                for (std::size_t leaf = 0; leaf < kLeafCount; ++leaf) {
                  std::byte* leaf_ptr = FieldLayout::LeafAt(
                      base + FieldLayout::
                                 template RowOffset<FieldAssembler, ScalarType>(
                                     sorted_row, policy::layout::NoRowTable{}
                                 ),
                      leaf,
                      stride
                  );
                  *std::bit_cast<ScalarType*>(leaf_ptr) =
                      static_cast<ScalarType>(field.At(i, j, leaf, joint_count)
                      );
                }
              }
            }
          }
      );
    }
  }

  // Copies the seeded and filled first copy into every other copy the field's
  // buffering keeps; a no-op for a single-buffered field.
  //
  // base: the block.
  // row_count: the rows.
  // segments: the segment table, or empty.
  // Example: Replicate(base, row_count, segments);
  static void Replicate(
      std::byte* base,
      std::size_t row_count,
      const std::vector<std::size_t>& segments
  ) {
    const std::size_t block_bytes = BlockBytes(row_count, segments);
    if (block_bytes > 0) {
      FieldBuffering::Replicate(base, block_bytes);
    }
  }
};

}  // namespace detail

}  // namespace achilles::engine::allocation
