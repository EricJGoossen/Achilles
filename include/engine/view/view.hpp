// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An algorithm's typed access to its fields.
// Doc: docs/code/engine_view_view.md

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
#include "engine/spec/field_binding.hpp"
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

namespace achilles::engine::view {

namespace detail {

// One field's RowTable inside a View, tagged with its field index so every
// slot is a distinct type.
// Example: detail::RowTableSlot<2, SegmentTable>
template <size_t I, typename Table>
struct RowTableSlot {
  Table table;  // the field's RowTable
};

// An empty table, a planar field's, is held as a static, so its slot is an
// empty base taking no space.
template <size_t I, typename Table>
  requires std::is_empty_v<Table>
struct RowTableSlot<I, Table> {
  static constexpr Table kTable{};  // the one empty table
};

// The table a slot holds.
//
// I: the field.
// Table: its RowTable.
// slot: the slot.
// Returns: its table.
// Example: detail::TableOf<2>(row_tables_)
template <size_t I, typename Table>
const Table& TableOf(const RowTableSlot<I, Table>& slot) {
  return slot.table;
}

// An empty slot's static table.
//
// I: the field.
// Table: its empty RowTable.
// Returns: the static table.
// Example: detail::TableOf<0>(row_tables_)
template <size_t I, typename Table>
  requires std::is_empty_v<Table>
const Table& TableOf(const RowTableSlot<I, Table>& /*slot*/) {
  return RowTableSlot<I, Table>::kTable;
}

// Every field's RowTable (RowTableSet below).
template <typename Fields, typename... Tables>
struct RowTableSet;

// Every field's RowTable, as an aggregate of slots rather than a std::tuple,
// so a View stays trivially copyable.
// Example: detail::RowTableSet<std::index_sequence<0, 1>, A, B>
template <size_t... Is, typename... Tables>
struct RowTableSet<std::index_sequence<Is...>, Tables...>
    : RowTableSlot<Is, Tables>... {};

}  // namespace detail

// A field-indexed view over memory it doesn't own: an algorithm's typed access
// to all its fields. Each field's own binding (layout, assembler, indexing,
// buffering, ordering) owns every formula placing and addressing it, so fields
// of different layouts sit side by side with no special casing. Trivially
// copyable; valid while the arena lives.
// Example: ABAView view = sim_state.ViewFor<ABAView>();
template <spec::FieldEnumLike EnumT, spec::FieldBindingLike... Bindings>
class View {
  static_assert(
      sizeof...(Bindings) == static_cast<size_t>(EnumT::kCount),
      "Binding pack size must equal EnumT::kCount."
  );

  using BindingTuple = std::tuple<Bindings...>;             // one per field
  static constexpr size_t kNumTypes = sizeof...(Bindings);  // its fields

 public:
  // Every distinct row order its fields are sized by, in first-field order: one
  // row count each. Nearly every View has one; a View pairing two row spaces (a
  // list and the joints it links to) has two.
  using Orderings =
      util::UniqueT<util::TypeList<typename Bindings::Ordering...>>;
  static constexpr size_t kNumOrderings =
      util::kSizeV<Orderings>;                          // row spaces
  using RowCounts = std::array<size_t, kNumOrderings>;  // one per ordering

  // Every field's RowTable, held by value: a segmented field's segment table,
  // every other field's empty, so a planar-only View is just its bases, row
  // counts and parities.
  using RowTables = detail::RowTableSet<
      std::make_index_sequence<sizeof...(Bindings)>,
      typename Bindings::Layout::template RowTable<
          typename Bindings::Assembler>...>;

  // A View over carved blocks. Each field's block holds its Indexing's
  // Count(rows) elements, rows being its ordering's row count; a
  // double-buffered field's base is its two-half region, and its parity says
  // which half it addresses.
  //
  // type_bases: each field's block, in field order.
  // row_counts: each ordering's rows, in Orderings order.
  // parities: each field's group parity, or null if single-buffered.
  // row_tables: each field's RowTable.
  // Example: View view(bases, {rows}, parities, tables);
  View(
      std::array<std::byte*, kNumTypes> type_bases,
      RowCounts row_counts,
      std::array<const policy::buffering::BufferParity*, kNumTypes> parities =
          {},
      RowTables row_tables = {}
  )
      : type_bases_(type_bases),
        row_counts_(row_counts),
        parities_(parities),
        row_tables_(row_tables) {}

  // Field F's binding.
  template <EnumT F>
  using Binding = std::tuple_element_t<static_cast<size_t>(F), BindingTuple>;

  // Field F's assembler.
  template <EnumT F>
  using Assembler = typename Binding<F>::Assembler;

  // Field F's own layout policy, per field, never assumed uniform.
  template <EnumT F>
  using FieldLayout = typename Binding<F>::Layout;

  // Field F's index space: how many elements its block holds, and how a
  // traversal's indices resolve to one.
  template <EnumT F>
  using FieldIndexing = typename Binding<F>::Indexing;

  // Field F's buffering: how many copies of its block, and which one it reads.
  template <EnumT F>
  using FieldBuffering = typename Binding<F>::Buffering;

  // How many rows field F's block is sized by: its own ordering's count.
  template <EnumT F>
  size_t Rows() const {
    return row_counts_
        [util::kIndexOfV<typename Binding<F>::Ordering, Orderings>];
  }

  // Field F's RowTable.
  template <EnumT F>
  using RowTable = typename FieldLayout<F>::template RowTable<Assembler<F>>;

  // Field F's scalar type.
  template <EnumT F>
  using Scalar = typename Assembler<F>::ScalarType;

  // What field F reads as at shape T: Scalar<F> for one instance, a batch of it
  // for several lanes at once. Indices count Ts: instances when scalar, batches
  // when batched.
  template <EnumT F, assembly::FieldShapeLike T>
  using Value = typename Assembler<F>::template Value<T>;

  // How many raw instances one T covers.
  //
  // T: a scalar or batch.
  // Returns: its lane count.
  // Example: std::size_t lanes = View::LaneSize<Batch>();
  template <assembly::FieldShapeLike T>
  static constexpr size_t LaneSize() {
    return util::LaneCountOf<T>();
  }

  // The row count, for a View whose fields share one row order: what a pass
  // over every row walks (EveryRowStep).
  size_t Size() const
    requires(kNumOrderings == 1)
  {
    return row_counts_[0];
  }

  // How many Ts field F's block holds.
  //
  // F: the field.
  // T: a scalar or batch.
  // Returns: its row count over T's lanes.
  // Example: for (std::size_t b = 0; b < view.NumBatches<F, Batch>(); ++b) {}
  template <EnumT F, assembly::FieldShapeLike T>
  size_t NumBatches() const {
    return FieldIndexing<F>::Count(Rows<F>()) / LaneSize<T>();
  }

  // Reads field F at `index`.
  //
  // F: the field.
  // T: a scalar or batch.
  // index: in Ts.
  // Returns: the value.
  // Example: auto qd = view.Load<ABAField::kJointVelocity, Batch>(group);
  template <EnumT F, assembly::FieldShapeLike T>
  Value<F, T> Load(size_t index) const {
    return Assembler<F>::template Read<T, FieldLayout<F>>(
        FieldAt<F, T>(index * LaneSize<T>()), FieldStrideBytes<F>()
    );
  }

  // Writes field F at `index`.
  //
  // F: the field.
  // T: a scalar or batch.
  // index: in Ts.
  // value: the value.
  // Example: view.Store<ABAField::kJointVelocity, Batch>(group, qd);
  template <EnumT F, assembly::FieldShapeLike T>
  void Store(size_t index, const Value<F, T>& value) const {
    Assembler<F>::template Write<T, FieldLayout<F>>(
        FieldAt<F, T>(index * LaneSize<T>()), FieldStrideBytes<F>(), value
    );
  }

  // One field's resolved base, stride and row addressing, cached for a hot
  // loop: what OpInvoker reads and writes an argument through.
  // Example: auto cursor = view.Field<ABAField::kJointVelocity>();
  template <EnumT F>
  class FieldCursor {
   public:
    // The index an argument of field F reads or writes at, given every index
    // the traversal handed and which one the argument names: field F's Indexing
    // policy's call, at compile time. A group index, or a BroadcastIndex --
    // broadcast when loaded, a reduction when stored.
    //
    // T: the shape read.
    // Slot: the ArgIndex the argument names.
    // Indices: the traversal's tuple type.
    // indices: the traversal's indices, ArgIndex order.
    // Returns: the index.
    // Example: auto at = cursor.Resolve<Batch, 0>(indices);
    template <assembly::FieldShapeLike T, size_t Slot, typename Indices>
    auto Resolve(const Indices& indices) const {
      return FieldIndexing<F>::template Resolve<Slot, LaneSize<T>()>(
          indices, rows_
      );
    }

    // Whether field F holds T itself, whole, per element -- a record, not a
    // scalar, batch or assembled value -- so an element can be handed out in
    // place (Ref) instead of copied.
    //
    // T: the type an Op names.
    // Returns: whether F's element is a T.
    // Example: static_assert(Cursor::template HoldsRecord<Lidar>());
    template <typename T>
    static constexpr bool HoldsRecord() {
      if constexpr (Assembler<F>::kNumFields != 1 || std::is_arithmetic_v<T> ||
                    xsimd::is_batch<T>::value) {
        return false;
      } else {
        return std::same_as<Value<F, T>, T>;
      }
    }
    // HoldsRecord's answer.
    template <typename T>
    static constexpr bool kHoldsRecord = HoldsRecord<T>();

    // Whether field F holds P as one lane group's memory exactly, so a group
    // can be handed out in place too: a batched value whose object is its
    // leaves' batches back to back, in a layout keeping a group's leaves
    // together (policy::layout::BlockedLayout).
    //
    // P: the batched type an Op names.
    // Returns: whether a lane group of F is a P.
    // Example: static_assert(Cursor::template HoldsBlock<Matrix6x6>());
    template <typename P>
    static constexpr bool HoldsBlock() {
      if constexpr (!FieldLayout<F>::kInPlaceBatches ||
                    !std::is_arithmetic_v<Scalar<F>>) {
        return false;
      } else {
        using Batch = xsimd::batch<Scalar<F>>;
        return std::same_as<Value<F, Batch>, P> &&
               sizeof(P) == Assembler<F>::kNumFields * sizeof(Batch) &&
               std::is_trivially_copyable_v<P>;
      }
    }
    // HoldsBlock's answer.
    template <typename P>
    static constexpr bool kHoldsBlock = HoldsBlock<P>();

    // The record at `index`, in place, to read or write without copying.
    //
    // T: the record.
    // index: the row.
    // Returns: the record in memory.
    // Example: Lidar* lidar = cursor.Ref<Lidar>(row);
    template <assembly::FieldShapeLike T>
      requires kHoldsRecord<T>
    T* Ref(size_t index) const {
      return std::bit_cast<T*>(ElementAt<T>(index));
    }
    // Lane group `index`'s batched value, in place.
    //
    // P: the batched type.
    // index: the lane group.
    // Returns: the group's memory, as a P.
    // Example: Matrix6x6* m = cursor.template Ref<Matrix6x6>(group);
    template <typename P>
      requires kHoldsBlock<P>
    P* Ref(size_t index) const {
      using Batch = xsimd::batch<Scalar<F>>;
      return std::bit_cast<P*>(ElementAt<Scalar<F>>(index * LaneSize<Batch>()));
    }

    // Reads at a group or row index.
    //
    // T: a scalar or batch.
    // index: in Ts.
    // Returns: the value.
    // Example: auto v = cursor.Load<Batch>(group);
    template <assembly::FieldShapeLike T>
    Value<F, T> Load(size_t index) const {
      return Assembler<F>::template Read<T, FieldLayout<F>>(
          ElementAt<T>(index * LaneSize<T>()), stride_
      );
    }

    // One row's value, splatted across every lane of T: an input's Load at a
    // BroadcastIndex.
    //
    // T: a scalar or batch.
    // index: the one row.
    // Returns: the value, broadcast.
    // Example: auto source = cursor.Load<Batch>(BroadcastIndex{row});
    template <assembly::FieldShapeLike T>
    Value<F, T> Load(policy::indexing::BroadcastIndex index) const {
      return Assembler<F>::template Broadcast<T, FieldLayout<F>>(
          ElementAt<T>(index.row), stride_
      );
    }

    // What an output starts from at a group index: what the field holds there,
    // since outputs are read/write.
    //
    // T: a scalar or batch.
    // index: in Ts.
    // Returns: the value.
    // Example: auto out = cursor.LoadOutput<Batch>(group);
    template <assembly::FieldShapeLike T>
    Value<F, T> LoadOutput(size_t index) const {
      return Load<T>(index);
    }
    // What an output starts from at a BroadcastIndex: zero, since it's a
    // reduction -- the Op's lanes add onto nothing, never onto a splat that
    // every lane would sum back in.
    //
    // T: a scalar or batch.
    // Returns: zero.
    // Example: auto out = cursor.LoadOutput<Batch>(BroadcastIndex{row});
    template <assembly::FieldShapeLike T>
    Value<F, T> LoadOutput(policy::indexing::BroadcastIndex /*index*/) const {
      return Assembler<F>::template Zero<T>();
    }

    // Writes at a group or row index.
    //
    // T: a scalar or batch.
    // index: in Ts.
    // value: the value.
    // Example: cursor.Store<Batch>(group, v);
    template <assembly::FieldShapeLike T>
    void Store(size_t index, const Value<F, T>& value) const {
      Assembler<F>::template Write<T, FieldLayout<F>>(
          ElementAt<T>(index * LaneSize<T>()), stride_, value
      );
    }

    // row += the sum of value's lanes that index.lanes names: a reduction,
    // read-modify-write at store time, so it lands on top of anything stored
    // there earlier in the same call.
    //
    // T: a scalar or batch.
    // index: the one row.
    // value: what's added.
    // Example: cursor.Store<Batch>(BroadcastIndex{row}, contributions);
    template <assembly::FieldShapeLike T>
    void Store(policy::indexing::BroadcastIndex index, const Value<F, T>& value)
        const {
      Assembler<F>::template Accumulate<T, FieldLayout<F>>(
          ElementAt<T>(index.row), stride_, value, index.lanes
      );
    }

   private:
    friend class View<EnumT, Bindings...>;
    // What F's layout addresses rows from, worked out once per cursor.
    using CursorTable =
        typename FieldLayout<F>::template CursorTable<Assembler<F>>;

    // A cursor over field F's block, with its layout's row addressing worked
    // out once rather than per row (SegmentedLayout::CursorTableOf).
    //
    // field0: the block's base.
    // stride: the distance between leaves.
    // rows: its rows.
    // table: its RowTable.
    // Example: return FieldCursor<F>(FieldBase<F>(), stride, rows, table);
    FieldCursor(
        std::byte* field0,
        size_t stride,
        size_t rows,
        const RowTable<F>& row_table
    )
        : field0_(field0),
          stride_(stride),
          rows_(rows),
          table_(FieldLayout<F>::template CursorTableOf<Assembler<F>>(
              field0, row_table
          )) {}

    // The address of `instance`, read as T.
    //
    // T: a scalar, batch or record.
    // instance: the raw row.
    // Returns: its address in leaf 0.
    // Example: ElementAt<T>(index * LaneSize<T>())
    template <typename T>
    std::byte* ElementAt(size_t instance) const {
      return FieldLayout<F>::template CursorElement<Assembler<F>, T>(
          field0_, table_, instance
      );
    }

    std::byte* field0_;                        // the block's base
    size_t stride_;                            // the distance between leaves
    size_t rows_;                              // its rows
    [[no_unique_address]] CursorTable table_;  // its layout's row bases
  };

  // A cursor over field F, for a hot loop.
  //
  // F: the field.
  // Returns: the cursor.
  // Example: auto cursor = view.Field<ABAField::kJointVelocity>();
  template <EnumT F>
  FieldCursor<F> Field() const {
    return FieldCursor<F>(
        FieldBase<F>(), FieldStrideBytes<F>(), Rows<F>(), FieldRowTable<F>()
    );
  }

  // A handle to one scalar of double-buffered field F's write half -- the half
  // its read side isn't on.
  //
  // F: a double-buffered field.
  // row: the row.
  // leaf: the scalar's position in F's Assembler order.
  // Returns: the handle.
  // Requires: row and leaf in range.
  // Example: view.WriteSlot<ABAField::kJointTorqueNext>(row, 0).Add(effort);
  template <EnumT F>
    requires policy::buffering::GroupBufferedLike<FieldBuffering<F>>
  memory::BufferedScalar<Scalar<F>> WriteSlot(size_t row, size_t leaf) const {
    assert(row < FieldIndexing<F>::Count(Rows<F>()));
    assert(leaf < Assembler<F>::kNumFields);
    std::byte* first_element = FieldLayout<F>::LeafAt(
        type_bases_[static_cast<size_t>(F)] +
            FieldLayout<F>::template RowOffset<Assembler<F>, Scalar<F>>(
                row, FieldRowTable<F>()
            ),
        leaf,
        FieldStrideBytes<F>()
    );
    return memory::BufferedScalar<Scalar<F>>(
        first_element, FieldBlockBytes<F>(), parities_[static_cast<size_t>(F)]
    );
  }

 private:
  // The distance between field F's leaves: its own layout's, over as many
  // elements as its Indexing says it holds.
  //
  // F: the field.
  // Returns: the stride, in bytes.
  // Example: std::size_t stride = FieldStrideBytes<F>();
  template <EnumT F>
  size_t FieldStrideBytes() const {
    return FieldLayout<F>::template StrideBytes<Assembler<F>>(
        FieldIndexing<F>::Count(Rows<F>())
    );
  }

  // Where field F's block starts: for a double-buffered field, whichever half
  // its side addresses now.
  //
  // F: the field.
  // Returns: the base.
  // Example: std::byte* base = FieldBase<F>();
  template <EnumT F>
  std::byte* FieldBase() const {
    return type_bases_[static_cast<size_t>(F)] +
           FieldBuffering<F>::ReadOffset(
               parities_[static_cast<size_t>(F)], FieldBlockBytes<F>()
           );
  }

  // The address of `instance`, read as T, in field F's block: its layout's call
  // (a fixed step, or a segment lookup).
  //
  // F: the field.
  // T: a scalar, batch or record.
  // instance: the raw row.
  // Returns: its address.
  // Example: FieldAt<F, T>(index * LaneSize<T>())
  template <EnumT F, typename T>
  std::byte* FieldAt(size_t instance) const {
    return FieldBase<F>() + FieldLayout<F>::template RowOffset<Assembler<F>, T>(
                                instance, FieldRowTable<F>()
                            );
  }

  // The bytes of one copy of field F's block: the distance between a
  // double-buffered field's halves.
  //
  // F: the field.
  // Returns: the bytes.
  // Example: std::size_t half = FieldBlockBytes<F>();
  template <EnumT F>
  size_t FieldBlockBytes() const {
    return FieldLayout<F>::template BlockBytes<Assembler<F>>(
        FieldIndexing<F>::Count(Rows<F>()), FieldRowTable<F>()
    );
  }

  // Field F's RowTable.
  //
  // F: the field.
  // Returns: the table.
  // Example: FieldLayout<F>::BlockBytes<A>(rows, FieldRowTable<F>())
  template <EnumT F>
  const RowTable<F>& FieldRowTable() const {
    using Slot = detail::RowTableSlot<static_cast<size_t>(F), RowTable<F>>;
    return detail::TableOf(static_cast<const Slot&>(row_tables_));
  }

  std::array<std::byte*, kNumTypes> type_bases_;  // each field's block
  RowCounts row_counts_;                          // each ordering's rows
  // Each field's group parity, or null if single-buffered.
  std::array<const policy::buffering::BufferParity*, kNumTypes> parities_;
  [[no_unique_address]] RowTables row_tables_;  // each field's RowTable
};

}  // namespace achilles::engine::view
