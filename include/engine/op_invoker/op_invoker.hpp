// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Calls an op with the field values a traversal points at.
// Doc: docs/code/engine_op_invoker_op_invoker.md

#pragma once

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>

#include "engine/op_invoker/op_initializer.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::op_invoker {

// Runs one Op over a View: built once per pass, it keeps one cursor per
// argument so the hot loop never repeats the View's lookups. Each call packs
// the traversal's indices into one tuple (ArgIndex order), loads every input
// and output at the element its field's Indexing resolves, calls the Op, and
// stores each output back. Outputs are read/write, except through a
// BroadcastIndex, where they're reductions. The Op is borrowed, not copied.
// Example: OpInvoker<PropagateVelocityOp, ABAView> invoker(view, op);
template <spec::OpLike Op, typename View>
  requires spec::ViewLike<View, typename Op::FieldEnum>
class OpInvoker : private OpInitializer<Op, View> {
 private:
  using InputSeq = std::make_index_sequence<Op::kInputs.size()>;
  using TraversalInputSeq =
      std::make_index_sequence<spec::kTraversalInputCountV<Op>>;
  using OutputSeq = std::make_index_sequence<Op::kOutputs.size()>;

  // The cursor for the I-th input's field.
  template <size_t I>
  using InputCursor = typename View::template FieldCursor<Op::kInputs[I].field>;
  // The cursor for the I-th output's field.
  template <size_t I>
  using OutputCursor =
      typename View::template FieldCursor<Op::kOutputs[I].field>;

  // Declared, never defined: names the input cursor tuple inside decltype.
  //
  // Is: every input.
  // Returns: the tuple type.
  // Example: decltype(InputCursorsType(InputSeq{}))
  template <size_t... Is>
  static auto InputCursorsType(std::index_sequence<Is...>)
      -> std::tuple<InputCursor<Is>...>;
  // Declared, never defined: names the output cursor tuple.
  //
  // Is: every output.
  // Returns: the tuple type.
  // Example: decltype(OutputCursorsType(OutputSeq{}))
  template <size_t... Is>
  static auto OutputCursorsType(std::index_sequence<Is...>)
      -> std::tuple<OutputCursor<Is>...>;

  using InputCursors = decltype(InputCursorsType(InputSeq{}));
  using OutputCursors = decltype(OutputCursorsType(OutputSeq{}));

  // One cursor per input, out of the View.
  //
  // Is: every input.
  // view: the View.
  // Returns: the cursors.
  // Example: MakeInputCursors(view, InputSeq{})
  template <size_t... Is>
  static InputCursors MakeInputCursors(View& view, std::index_sequence<Is...>) {
    return InputCursors(view.template Field<Op::kInputs[Is].field>()...);
  }
  // One cursor per output, out of the View.
  //
  // Is: every output.
  // view: the View.
  // Returns: the cursors.
  // Example: MakeOutputCursors(view, OutputSeq{})
  template <size_t... Is>
  static OutputCursors
  MakeOutputCursors(View& view, std::index_sequence<Is...>) {
    return OutputCursors(view.template Field<Op::kOutputs[Is].field>()...);
  }

 public:
  // An invoker over `view`, borrowing `op`.
  //
  // view: the View the Op runs over.
  // op: the Op, outliving this.
  // Example: OpInvoker<Op, View> invoker(view, op);
  explicit OpInvoker(View& view, const Op& op)
      : OpInitializer<Op, View>(view, op),
        op_(&op),
        input_cursors_(MakeInputCursors(view, InputSeq{})),
        output_cursors_(MakeOutputCursors(view, OutputSeq{})) {}

 private:
  // The T the I-th input is gathered as: operator()'s own declared parameter
  // type names it, so a batched field needs no different handling.
  template <size_t I>
  using InputParam = std::remove_cvref_t<
      std::tuple_element_t<I, util::ArgsOfT<decltype(&Op::operator())>>>;
  // The T the I-th output is scattered as: its declared pointer's pointee.
  template <size_t I>
  using OutputParam = std::remove_pointer_t<std::tuple_element_t<
      Op::kInputs.size() + spec::kTraversalInputCountV<Op> + I,
      util::ArgsOfT<decltype(&Op::operator())>>>;

  // The K-th kTraversalInputs value: the tuple slot it names, unchanged.
  //
  // K: the traversal input.
  // Indices: the traversal's tuple type.
  // indices: the traversal's indices.
  // Returns: the slot's value.
  // Example: TraversalInputAt<0>(indices)
  template <size_t K, typename Indices>
  static const auto& TraversalInputAt(const Indices& indices) {
    return std::get<static_cast<size_t>(Op::kTraversalInputs[K])>(indices);
  }

  // Gathers one argument at the element its field's Indexing resolves
  // `indices` to for Index: the only place an ArgData::index is read. A
  // BroadcastIndex picks the broadcasting Load.
  //
  // T: the shape read.
  // Index: the argument's ArgIndex.
  // cursor: its field's cursor.
  // indices: the traversal's indices.
  // Returns: the value.
  // Example: LoadAt<Batch, ArgIndex::kParent>(cursor, indices)
  template <typename T, spec::ArgIndex Index, typename Cursor, typename Indices>
  static auto LoadAt(const Cursor& cursor, const Indices& indices) {
    return cursor.template Load<T>(
        cursor.template Resolve<T, static_cast<size_t>(Index)>(indices)
    );
  }
  // What an output starts from: its field's value there, or zero at a
  // BroadcastIndex.
  //
  // T: the shape read.
  // Index: the argument's ArgIndex.
  // cursor: its field's cursor.
  // indices: the traversal's indices.
  // Returns: the starting value.
  // Example: LoadOutputAt<Batch, ArgIndex::kTarget>(cursor, indices)
  template <typename T, spec::ArgIndex Index, typename Cursor, typename Indices>
  static auto LoadOutputAt(const Cursor& cursor, const Indices& indices) {
    return cursor.template LoadOutput<T>(
        cursor.template Resolve<T, static_cast<size_t>(Index)>(indices)
    );
  }
  // Scatters one output back: a plain store, or a reduction at a
  // BroadcastIndex.
  //
  // T: the shape written.
  // Index: the argument's ArgIndex.
  // cursor: (out) its field's cursor.
  // indices: the traversal's indices.
  // value: the output.
  // Example: StoreAt<Batch, ArgIndex::kTarget>(cursor, indices, value);
  template <
      typename T,
      spec::ArgIndex Index,
      typename Cursor,
      typename Indices,
      typename ValueT>
  static void StoreAt(
      const Cursor& cursor, const Indices& indices, const ValueT& value
  ) {
    cursor.template Store<T>(
        cursor.template Resolve<T, static_cast<size_t>(Index)>(indices), value
    );
  }

  // --- In place or copied ---

  // Whether an argument is handed in place, rather than copied in and out: the
  // field holds the Op's own parameter type P as a whole record (copying a
  // lidar's beams would cost far more than the Op's own work) or as a lane
  // group's batched value (kHoldsBlock), and the argument names one element,
  // not a broadcast row.
  template <typename P, spec::ArgIndex Index, typename Cursor, typename Indices>
  static constexpr bool kInPlace =
      (Cursor::template kHoldsRecord<spec::ParamScalarT<P>> ||
       Cursor::template kHoldsBlock<P>) &&
      std::same_as<
          decltype(std::declval<const Cursor&>()
                       .template Resolve<
                           spec::ParamScalarT<P>,
                           static_cast<size_t>(Index
                           )>(std::declval<const Indices&>())),
          size_t>;

  // Whether output I's field is also an input: then it keeps the copy, so the
  // Op never sees its own write through that input mid-call.
  template <size_t I>
  static constexpr bool kOutputAlsoRead =
      std::ranges::any_of(Op::kInputs, [](const auto& input) {
        return input.field == Op::kOutputs[I].field;
      });

  // Input I's cursor type.
  template <size_t I>
  using InputCursorT = std::tuple_element_t<I, InputCursors>;
  // Output I's cursor type.
  template <size_t I>
  using OutputCursorT = std::tuple_element_t<I, OutputCursors>;

  // Whether input I is handed in place.
  template <size_t I, typename Indices>
  static constexpr bool kInputInPlace =
      kInPlace<InputParam<I>, Op::kInputs[I].index, InputCursorT<I>, Indices>;
  // Whether output I is written in place.
  template <size_t I, typename Indices>
  static constexpr bool kOutputInPlace =
      !kOutputAlsoRead<I> && kInPlace<
                                 OutputParam<I>,
                                 Op::kOutputs[I].index,
                                 OutputCursorT<I>,
                                 Indices>;

  // Input I as the record in memory.
  //
  // I: the input.
  // indices: the traversal's indices.
  // Returns: a reference into the field.
  // Example: InputAt<0>(indices)
  template <size_t I, typename Indices>
    requires kInputInPlace<I, Indices>
  const InputParam<I>& InputAt(const Indices& indices) const {
    const auto& cursor = std::get<I>(this->input_cursors_);
    return *cursor.template Ref<InputParam<I>>(
        cursor.template Resolve<
            InputParam<I>,
            static_cast<size_t>(Op::kInputs[I].index)>(indices)
    );
  }
  // Input I, gathered.
  //
  // I: the input.
  // indices: the traversal's indices.
  // Returns: its value.
  // Example: InputAt<0>(indices)
  template <size_t I, typename Indices>
    requires(!kInputInPlace<I, Indices>)
  auto InputAt(const Indices& indices) const {
    return LoadAt<spec::ParamScalarT<InputParam<I>>, Op::kInputs[I].index>(
        std::get<I>(this->input_cursors_), indices
    );
  }

  // An output the Op writes into its own copy, stored back after the call.
  // Example: CopiedOutput<Velocity>{loaded}
  template <typename T>
  struct CopiedOutput {
    T value;  // the Op's copy
  };
  // An output the Op writes in memory, through the record itself.
  // Example: InPlaceOutput<LidarScan>{cursor.Ref<LidarScan>(row)}
  template <typename T>
  struct InPlaceOutput {
    T* record;  // the record in memory
  };
  // Where the Op writes a copied output: its copy.
  //
  // output: the output.
  // Returns: the copy.
  // Example: Target(std::get<0>(outputs))
  template <typename T>
  static T* Target(CopiedOutput<T>& output) {
    return &output.value;
  }
  // Where the Op writes an in-place output: the record.
  //
  // output: the output.
  // Returns: the record.
  // Example: Target(std::get<0>(outputs))
  template <typename T>
  static T* Target(InPlaceOutput<T>& output) {
    return output.record;
  }

  // Output I, as the record in memory.
  //
  // I: the output.
  // indices: the traversal's indices.
  // Returns: the record.
  // Example: OutputAt<0>(indices)
  template <size_t I, typename Indices>
    requires kOutputInPlace<I, Indices>
  InPlaceOutput<OutputParam<I>> OutputAt(const Indices& indices) const {
    const auto& cursor = std::get<I>(this->output_cursors_);
    return {cursor.template Ref<OutputParam<I>>(
        cursor.template Resolve<
            OutputParam<I>,
            static_cast<size_t>(Op::kOutputs[I].index)>(indices)
    )};
  }
  // Output I, loaded into a copy.
  //
  // I: the output.
  // indices: the traversal's indices.
  // Returns: the copy.
  // Example: OutputAt<0>(indices)
  template <size_t I, typename Indices>
    requires(!kOutputInPlace<I, Indices>)
  CopiedOutput<OutputParam<I>> OutputAt(const Indices& indices) const {
    return {
        LoadOutputAt<spec::ParamScalarT<OutputParam<I>>, Op::kOutputs[I].index>(
            std::get<I>(this->output_cursors_), indices
        )
    };
  }

  // An in-place output is already written: nothing to store.
  //
  // I: the output.
  // Example: Commit<0>(output, indices);
  template <size_t I, typename Indices>
  void Commit(
      const InPlaceOutput<OutputParam<I>>& /*output*/,
      const Indices& /*indices*/
  ) const {}
  // Stores a copied output back.
  //
  // I: the output.
  // output: its copy.
  // indices: the traversal's indices.
  // Example: Commit<0>(output, indices);
  template <size_t I, typename Indices>
  void Commit(
      const CopiedOutput<OutputParam<I>>& output, const Indices& indices
  ) const {
    StoreAt<spec::ParamScalarT<OutputParam<I>>, Op::kOutputs[I].index>(
        std::get<I>(this->output_cursors_), indices, output.value
    );
  }

  // One call: loads every output, calls the Op with its inputs, traversal
  // inputs and outputs, then stores every output back in kOutputs order.
  //
  // Indices: the traversal's tuple type.
  // InIs: every input.
  // TrIs: every traversal input.
  // OutIs: every output.
  // indices: the traversal's indices.
  // Example: Invoke(indices, InputSeq{}, TraversalInputSeq{}, OutputSeq{});
  template <typename Indices, size_t... InIs, size_t... TrIs, size_t... OutIs>
  void
  Invoke(const Indices& indices, std::index_sequence<InIs...>, std::index_sequence<TrIs...>, std::index_sequence<OutIs...>)
      const {
    auto outputs = std::tuple{OutputAt<OutIs>(indices)...};

    this->op_->operator()(
        InputAt<InIs>(indices)...,
        TraversalInputAt<TrIs>(indices)...,
        Target(std::get<OutIs>(outputs))...
    );

    (Commit<OutIs>(std::get<OutIs>(outputs), indices), ...);
  }

  const Op* op_;                  // the Op, borrowed
  InputCursors input_cursors_;    // one per kInputs entry
  OutputCursors output_cursors_;  // one per kOutputs entry

 public:
  // Runs the Op at one (target, source, ...) from its traversal.
  //
  // SourceIndex: a group index or a BroadcastIndex.
  // Extra: further indices: a scene row, partners, a PairStructure.
  // target_index: the group visited.
  // source_index: its source.
  // extra: the rest, in ArgIndex order.
  // Example: invoker(group, parent_group);
  template <typename SourceIndex, typename... Extra>
  void operator()(
      size_t target_index, SourceIndex source_index, const Extra&... extra
  ) const {
    this->Invoke(
        std::tuple<size_t, SourceIndex, Extra...>{
            target_index, source_index, extra...
        },
        InputSeq{},
        TraversalInputSeq{},
        OutputSeq{}
    );
  }

  // Runs the Op's Initialize at the base row.
  //
  // base_index: the base row.
  // Example: invoker.Initialize(base_row);
  void Initialize(size_t base_index) const
    requires spec::OpHasInit<Op>
  {
    this->InitializeAt(base_index);
  }
};

}  // namespace achilles::engine::op_invoker
