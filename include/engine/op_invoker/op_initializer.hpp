// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Calls an op's Initialize at the base row, for ops that declare one.

#pragma once

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>

#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::op_invoker {

// The optional half of an invoker that calls Op::Initialize at the base row,
// gathering and scattering through its own kInitInputs and kInitOutputs
// cursors -- a field can appear in both an Op's arrays at different indices.
// Kept apart, and empty for an Op without one, so OpInvoker never names
// kInitInputs for an Op that never declared it.
// Example: class OpInvoker : private OpInitializer<Op, View> { ... };
template <typename Op, typename View, bool HasInit = spec::OpHasInit<Op>>
class OpInitializer {
 protected:
  // An Op with no Initialize: nothing to build.
  explicit OpInitializer(View&, const Op&) {}
};

// An Op with Initialize: its init cursors, and the call.
template <typename Op, typename View>
class OpInitializer<Op, View, true> {
  using InitInputSeq = std::make_index_sequence<Op::kInitInputs.size()>;
  using InitOutputSeq = std::make_index_sequence<Op::kInitOutputs.size()>;

  // The cursor for Initialize's I-th input field.
  template <size_t I>
  using InitInputCursor =
      typename View::template FieldCursor<Op::kInitInputs[I].field>;
  // The cursor for Initialize's I-th output field.
  template <size_t I>
  using InitOutputCursor =
      typename View::template FieldCursor<Op::kInitOutputs[I].field>;

  // Declared, never defined: names the init input cursor tuple inside decltype.
  //
  // Is: every init input.
  // Returns: the tuple type.
  // Example: decltype(InitInputCursorsType(InitInputSeq{}))
  template <size_t... Is>
  static auto InitInputCursorsType(std::index_sequence<Is...>)
      -> std::tuple<InitInputCursor<Is>...>;
  // Declared, never defined: names the init output cursor tuple.
  //
  // Is: every init output.
  // Returns: the tuple type.
  // Example: decltype(InitOutputCursorsType(InitOutputSeq{}))
  template <size_t... Is>
  static auto InitOutputCursorsType(std::index_sequence<Is...>)
      -> std::tuple<InitOutputCursor<Is>...>;

  using InitInputCursors = decltype(InitInputCursorsType(InitInputSeq{}));
  using InitOutputCursors = decltype(InitOutputCursorsType(InitOutputSeq{}));

  // One cursor per init input, out of the View.
  //
  // Is: every init input.
  // view: the View.
  // Returns: the cursors.
  // Example: MakeInitInputCursors(view, InitInputSeq{})
  template <size_t... Is>
  static InitInputCursors
  MakeInitInputCursors(View& view, std::index_sequence<Is...>) {
    return InitInputCursors(view.template Field<Op::kInitInputs[Is].field>()...
    );
  }
  // One cursor per init output, out of the View.
  //
  // Is: every init output.
  // view: the View.
  // Returns: the cursors.
  // Example: MakeInitOutputCursors(view, InitOutputSeq{})
  template <size_t... Is>
  static InitOutputCursors
  MakeInitOutputCursors(View& view, std::index_sequence<Is...>) {
    return InitOutputCursors(view.template Field<Op::kInitOutputs[Is].field>(
    )...);
  }

  // Initialize's I-th input type, as declared, plain.
  template <size_t I>
  using InitInputParam = std::remove_cvref_t<
      std::tuple_element_t<I, util::ArgsOfT<decltype(&Op::Initialize)>>>;
  // Initialize's I-th output type, pointed to.
  template <size_t I>
  using InitOutputParam = std::remove_pointer_t<std::tuple_element_t<
      Op::kInitInputs.size() + I,
      util::ArgsOfT<decltype(&Op::Initialize)>>>;

 protected:
  // Builds the init cursors; borrows the Op.
  //
  // view: the View.
  // op: the Op, outliving this.
  // Example: OpInitializer<Op, View>(view, op)
  explicit OpInitializer(View& view, const Op& op)
      : init_op_(&op),
        init_input_cursors_(MakeInitInputCursors(view, InitInputSeq{})),
        init_output_cursors_(MakeInitOutputCursors(view, InitOutputSeq{})) {}

  // Calls Initialize at `base_index`: gather, call, scatter.
  //
  // base_index: the base row.
  // Example: this->InitializeAt(base_row);
  void InitializeAt(size_t base_index) const {
    InitializeImpl(base_index, InitInputSeq{}, InitOutputSeq{});
  }

 private:
  // Loads every init input and output at `base_index`, calls Initialize, and
  // stores every output back.
  //
  // InIs: every init input.
  // OutIs: every init output.
  // base_index: the base row.
  // Example: InitializeImpl(base, InitInputSeq{}, InitOutputSeq{});
  template <size_t... InIs, size_t... OutIs>
  void
  InitializeImpl(size_t base_index, std::index_sequence<InIs...>, std::index_sequence<OutIs...>)
      const {
    std::tuple<InitOutputParam<OutIs>...> outputs{
        std::get<OutIs>(init_output_cursors_)
            .template Load<spec::ParamScalarT<InitOutputParam<OutIs>>>(
                base_index
            )...
    };

    init_op_->Initialize(
        std::get<InIs>(init_input_cursors_)
            .template Load<spec::ParamScalarT<InitInputParam<InIs>>>(base_index
            )...,
        &std::get<OutIs>(outputs)...
    );

    (std::get<OutIs>(init_output_cursors_)
         .template Store<spec::ParamScalarT<InitOutputParam<OutIs>>>(
             base_index, std::get<OutIs>(outputs)
         ),
     ...);
  }

  const Op* init_op_;                      // the Op, borrowed
  InitInputCursors init_input_cursors_;    // one per kInitInputs entry
  InitOutputCursors init_output_cursors_;  // one per kInitOutputs entry
};

}  // namespace achilles::engine::op_invoker
