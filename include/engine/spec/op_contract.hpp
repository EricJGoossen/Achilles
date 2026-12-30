// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What an op must declare: OpLike, OpHasInit, OpFitsViewLike.

#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>

#include "engine/spec/arg_data.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::spec {

// How many values an Op takes straight from its traversal rather than a
// field: its kTraversalInputs, slots of the traversal's tuple handed over
// as-is after kInputs' parameters, such as a pair call's PairStructure. None
// by default.
template <typename T>
inline constexpr size_t kTraversalInputCountV = 0;

template <typename T>
  requires requires {
    {
      T::kTraversalInputs
    } -> std::same_as<const std::array<ArgIndex, T::kTraversalInputs.size()>&>;
  }

// An Op that declares kTraversalInputs: that many.
inline constexpr size_t kTraversalInputCountV<T> = T::kTraversalInputs.size();

// Guarantees T is an Op: kInputs and kOutputs as ArgData arrays, and a void
// operator() taking one `const P&` per input, then one `const T&` per
// traversal input, then one `P*` per output -- read/write, loaded before the
// call and stored after, or a lane reduction through a BroadcastIndex.
template <typename T>
concept OpLike = requires(T a) {
  requires std::same_as<util::ReturnTypeOfT<decltype(&T::operator())>, void>;

  {
    T::kInputs
  } -> std::same_as<
        const std::array<ArgData<typename T::FieldEnum>, T::kInputs.size()>&>;
  {
    T::kOutputs
  } -> std::same_as<
        const std::array<ArgData<typename T::FieldEnum>, T::kOutputs.size()>&>;

  // Nested requirement: arbitrary bool constant-expression check
  requires util::kArityOfV<decltype(&T::operator())> ==
               T::kInputs.size() + kTraversalInputCountV<T> +
                   T::kOutputs.size();
};

// Detects an Op's optional Initialize, with kInitInputs and kInitOutputs:
// called once at the base row before a pass's Apply, to seed what its first
// (root) iteration reads as a parent -- a root joint's world transform, a
// zeroed accumulator. OpInvoker builds Initialize's cursors only for Ops that
// have one.
template <typename T>
concept OpHasInit = requires(T a) {
  requires std::same_as<util::ReturnTypeOfT<decltype(&T::Initialize)>, void>;

  {
    T::kInitInputs
  }
  -> std::same_as<
      const std::array<ArgData<typename T::FieldEnum>, T::kInitInputs.size()>&>;
  {
    T::kInitOutputs
  } -> std::same_as<const std::array<
        ArgData<typename T::FieldEnum>,
        T::kInitOutputs.size()>&>;

  requires util::kArityOfV<decltype(&T::Initialize)> ==
               T::kInitInputs.size() + T::kInitOutputs.size();
};

// The T an Op parameter of type P asks its field to be read as: P itself, a
// whole record, unless P names a ScalarType.
// Example: ParamScalarT<Vector3<Batch>>  // Batch
template <typename P>
struct ParamScalar {
  using Type = P;
};

template <typename P>
  requires requires { typename P::ScalarType; }

// A domain type's own ScalarType: Vector3<float> reads as float.
struct ParamScalar<P> {
  using Type = typename P::ScalarType;
};

// The T parameter type P is read as (ParamScalar).
template <typename P>
using ParamScalarT = typename ParamScalar<P>::Type;

// Whether operator()'s I-th input is exactly `const P&`, P being what reading
// kInputs[I].field as ParamScalarT<P> gives. False rather than an error for a
// malformed parameter, so OpFitsViewLike stays an ordinary bool.
//
// Op: the Op.
// View: the View it runs over.
// I: the input.
// Returns: whether it matches.
// Example: InputArgMatchesView<Op, View, 0>()
template <typename Op, typename View, size_t I>
consteval bool InputArgMatchesView() {
  using Declared =
      std::tuple_element_t<I, util::ArgsOfT<decltype(&Op::operator())>>;
  if constexpr (!std::is_lvalue_reference_v<Declared> ||
                !std::is_const_v<std::remove_reference_t<Declared>>) {
    return false;
  } else {
    using Plain = std::remove_cvref_t<Declared>;
    return std::is_same_v<
        Declared,
        const typename View::
            template Value<Op::kInputs[I].field, ParamScalarT<Plain>>&>;
  }
}

// Whether operator()'s J-th output, after every input and traversal input, is
// exactly `P*` for kOutputs[J].field.
//
// Op: the Op.
// View: the View it runs over.
// J: the output.
// Returns: whether it matches.
// Example: OutputArgMatchesView<Op, View, 0>()
template <typename Op, typename View, size_t J>
consteval bool OutputArgMatchesView() {
  using Declared = std::tuple_element_t<
      Op::kInputs.size() + kTraversalInputCountV<Op> + J,
      util::ArgsOfT<decltype(&Op::operator())>>;
  if constexpr (!std::is_pointer_v<Declared>) {
    return false;
  } else {
    using Plain = std::remove_pointer_t<Declared>;
    return std::is_same_v<
        Declared,
        typename View::
            template Value<Op::kOutputs[J].field, ParamScalarT<Plain>>*>;
  }
}

// Whether every input and output of operator() matches its field.
//
// Op: the Op.
// View: the View it runs over.
// InIs: every input.
// OutIs: every output.
// Returns: whether they all match.
// Example: ArgTypesMatchViewImpl<Op, View>(inputs, outputs)
template <typename Op, typename View, size_t... InIs, size_t... OutIs>
consteval bool
ArgTypesMatchViewImpl(std::index_sequence<InIs...>, std::index_sequence<OutIs...>) {
  return (InputArgMatchesView<Op, View, InIs>() && ...) &&
         (OutputArgMatchesView<Op, View, OutIs>() && ...);
}

// InputArgMatchesView for Initialize's I-th input, against kInitInputs: kept
// separate, as OpInvoker and OpInitializer keep the two paths.
//
// Op: the Op.
// View: the View it runs over.
// I: the input.
// Returns: whether it matches.
// Example: InitInputArgMatchesView<Op, View, 0>()
template <typename Op, typename View, size_t I>
consteval bool InitInputArgMatchesView() {
  using Declared =
      std::tuple_element_t<I, util::ArgsOfT<decltype(&Op::Initialize)>>;
  if constexpr (!std::is_lvalue_reference_v<Declared> ||
                !std::is_const_v<std::remove_reference_t<Declared>>) {
    return false;
  } else {
    using Plain = std::remove_cvref_t<Declared>;
    return std::is_same_v<
        Declared,
        const typename View::
            template Value<Op::kInitInputs[I].field, ParamScalarT<Plain>>&>;
  }
}

// OutputArgMatchesView for Initialize's J-th output, against kInitOutputs.
//
// Op: the Op.
// View: the View it runs over.
// J: the output.
// Returns: whether it matches.
// Example: InitOutputArgMatchesView<Op, View, 0>()
template <typename Op, typename View, size_t J>
consteval bool InitOutputArgMatchesView() {
  using Declared = std::tuple_element_t<
      Op::kInitInputs.size() + J,
      util::ArgsOfT<decltype(&Op::Initialize)>>;
  if constexpr (!std::is_pointer_v<Declared>) {
    return false;
  } else {
    using Plain = std::remove_pointer_t<Declared>;
    return std::is_same_v<
        Declared,
        typename View::
            template Value<Op::kInitOutputs[J].field, ParamScalarT<Plain>>*>;
  }
}

// Whether every input and output of Initialize matches its field.
//
// Op: the Op.
// View: the View it runs over.
// InIs: every init input.
// OutIs: every init output.
// Returns: whether they all match.
// Example: InitArgTypesMatchViewImpl<Op, View>(inputs, outputs)
template <typename Op, typename View, size_t... InIs, size_t... OutIs>
consteval bool
InitArgTypesMatchViewImpl(std::index_sequence<InIs...>, std::index_sequence<OutIs...>) {
  return (InitInputArgMatchesView<Op, View, InIs>() && ...) &&
         (InitOutputArgMatchesView<Op, View, OutIs>() && ...);
}

// Whether Initialize matches its fields; an Op without one trivially passes.
//
// Op: the Op.
// View: the View it runs over.
// Returns: whether it matches, or true.
// Example: InitArgsMatchViewIfPresent<Op, View>()
template <typename Op, typename View>
consteval bool InitArgsMatchViewIfPresent() {
  if constexpr (OpHasInit<Op>) {
    return InitArgTypesMatchViewImpl<Op, View>(
        std::make_index_sequence<Op::kInitInputs.size()>{},
        std::make_index_sequence<Op::kInitOutputs.size()>{}
    );
  } else {
    return true;
  }
}

// Guarantees Op pairs with View: operator()'s parameters, in order, are
// exactly what kInputs and kOutputs read and write from the View, and
// Initialize's likewise. Otherwise reordering an array without its parameters
// compiles and silently pairs the wrong field with the wrong parameter.
// Works unchanged for scalar, batched and mixed Ops.
template <typename Op, typename View>
concept OpFitsViewLike =
    OpLike<Op> && spec::ViewLike<View, typename Op::FieldEnum> &&
    ArgTypesMatchViewImpl<Op, View>(
        std::make_index_sequence<Op::kInputs.size()>{},
        std::make_index_sequence<Op::kOutputs.size()>{}
    ) &&
    InitArgsMatchViewIfPresent<Op, View>();

}  // namespace achilles::engine::spec
