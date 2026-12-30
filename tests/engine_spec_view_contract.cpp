// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept checks for include/engine/spec/view_contract.hpp. Compile-time
// only.
#include <cstddef>
#include <cstdint>

#include "algorithms/aba/aba_data.hpp"
#include "engine/spec/view_contract.hpp"
#include "support/assembler_archetype.hpp"
#include "support/toy_field.hpp"

using achilles::engine::spec::ViewLike;
using achilles::test_support::AssemblerArchetype;
using achilles::test_support::ToyField;
using achilles::test_support::ToyView;

// Every check in this file is compile-time-only (concepts, no runtime
// component) -- see engine_spec_field_contract.cpp for why these are still
// TESTs (empty bodies, real assertion is the static_assert above) rather
// than bare file-scope static_asserts.

namespace {

// ToyView (support/toy_field.hpp) is a real ViewFactory<...>
// instantiation, already checked in that header; ABAView is the
// real, already-shipping production view. Both confirmed ViewLike here
// too so a regression in either shows up as a failure in this file
// specifically.
static_assert(ViewLike<ToyView, ToyField>);
static_assert(ViewLike<
              achilles::algorithms::aba::ABAView,
              achilles::algorithms::aba::ABAField>);

// A type with none of the required nested types/methods must fail
// ViewLike outright, not fail to compile -- concepts are meant to be
// checkable, not just satisfiable.
template <typename EnumT>
struct NotAView {};
static_assert(!ViewLike<NotAView<ToyField>, ToyField>);

}  // namespace

namespace {

// One field, for the view archetypes.
enum class OneField : std::uint8_t { kField, kCount };

// Exactly what ViewLike requires of a view over OneField: its one field's
// scalar, Assembler and Value, and a cursor whose const Load and Store
// gather and scatter by index. Its Assembler doesn't batch, so it needs no
// batched shape.
struct ViewArchetype {
  template <OneField F>
  using Scalar = float;
  template <OneField F>
  using Assembler = AssemblerArchetype;
  template <OneField F, typename T>
  using Value = T;

  template <OneField F>
  struct FieldCursor {
    template <typename T>
    T Load(std::size_t /*index*/) const {
      return T{};
    }
    template <typename T>
    void Store(std::size_t /*index*/, const T& /*value*/) const {}
  };

  template <OneField F>
  FieldCursor<F> Field() {
    return {};
  }
};
static_assert(ViewLike<ViewArchetype, OneField>);

// With one field, a view of that field at its scalar, and of that field at
// every shape it needs, is the whole view.
using ViewFieldForArchetype = ViewArchetype;
static_assert(achilles::engine::spec::ViewFieldForLike<
              ViewFieldForArchetype,
              OneField,
              OneField::kField,
              float>);
using ViewFieldArchetype = ViewArchetype;
static_assert(achilles::engine::spec::ViewFieldLike<
              ViewFieldArchetype,
              OneField,
              OneField::kField>);

}  // namespace
