// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Reads each field's traits: sharing, ordering, indexing, layout, buffering.
// Doc: docs/code/engine_binding.md

#pragma once

#include <concepts>
#include <string_view>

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
#include "util/tmp.hpp"

namespace achilles::engine {

// A field's optional policies, read out of the same Traits<F> its
// Assembler lives in: SharedAs, Ordering, Indexing and Buffering are
// detected, each with a default; Layout is mandatory. A new ordering or
// layout is a new policy type, never a branch here.
//
// clang-format off
//   template <> struct SomeFieldTraits<Field::kJointPosition> {
//     using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
//     using SharedAs  = JointPositionSlot;                     // optional
//     using Ordering  = policy::ordering::TopologicalOrdering;  // optional
//     using Indexing  = policy::indexing::RowIndexing;          // optional
//     using Buffering = policy::buffering::SingleBuffering;     // optional
//     using Layout    = policy::layout::PlanarLayout;           // required
//   };
// clang-format on

// One address per SharedAs tag, with no RTTI: the key SimAllocator dedups
// shared slots on.
template <typename Tag>
inline constexpr char kSlotStorage = 0;

// A SharedAs tag's identity.
//
// Tag: the slot tag.
// Returns: its unique address.
// Example: if (SlotId<JointPositionSlot>() == key) { ... }
template <typename Tag>
constexpr const void* SlotId() noexcept {
  return &kSlotStorage<Tag>;
}

// Detects whether field F shares its block through a SharedAs slot; without
// one it's private to the field.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
concept FieldHasSlot = requires { typename Traits<F>::SharedAs; };

namespace detail {

// A Traits' declared Ordering, for util::DetectedOrT to detect.
template <typename T>
using DeclaredOrdering = typename T::Ordering;
// A Traits' declared Indexing, for util::DetectedOrT to detect.
template <typename T>
using DeclaredIndexing = typename T::Indexing;
// A Traits' declared Buffering, for util::DetectedOrT to detect.
template <typename T>
using DeclaredBuffering = typename T::Buffering;

// P itself, constrained so a declared policy that isn't an ordering fails
// naming OrderingPolicyLike.
template <policy::ordering::OrderingPolicyLike P>
using CheckedOrdering = P;
// P itself, constrained to IndexingPolicyLike.
template <policy::indexing::IndexingPolicyLike P>
using CheckedIndexing = P;
// P itself, constrained to BufferingPolicyLike.
template <policy::buffering::BufferingPolicyLike P>
using CheckedBuffering = P;

}  // namespace detail

// Field F's ordering: its declared one, or LinearOrdering (every instance
// stands alone).
template <typename EnumT, template <EnumT> class Traits, EnumT F>
using FieldOrderingT = detail::CheckedOrdering<util::DetectedOrT<
    policy::ordering::LinearOrdering,
    detail::DeclaredOrdering,
    Traits<F>>>;

// Field F's index space: its declared one, or RowIndexing (one value per row).
// A field holding one value per lane group names GroupIndexing instead.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
using FieldIndexingT = detail::CheckedIndexing<util::DetectedOrT<
    policy::indexing::RowIndexing,
    detail::DeclaredIndexing,
    Traits<F>>>;

// Field F's buffering: its declared one, or SingleBuffering (one block, read in
// place). A field one side writes while another reads the last value names
// DoubleBuffering instead.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
using FieldBufferingT = detail::CheckedBuffering<util::DetectedOrT<
    policy::buffering::SingleBuffering,
    detail::DeclaredBuffering,
    Traits<F>>>;

// Detects whether field F declares its Layout, which every field must.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
concept FieldHasLayout = requires { typename Traits<F>::Layout; };

// Field F's layout, with no fallback: this primary template only fails, with
// a clear message, when Traits<F>::Layout is missing.
// Example: using Layout = typename ResolvedFieldLayout<E, T, F>::Type;
template <typename EnumT, template <EnumT> class Traits, EnumT F>
struct ResolvedFieldLayout {
  static_assert(
      FieldHasLayout<EnumT, Traits, F>,
      "Traits<F>::Layout is mandatory -- every field must declare an "
      "explicit layout policy (e.g. policy::layout::PlanarLayout)."
  );
};

// A field that declares its Layout: that one, checked LayoutPolicyLike.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
  requires FieldHasLayout<EnumT, Traits, F>
struct ResolvedFieldLayout<EnumT, Traits, F> {
  using Type = typename Traits<F>::Layout;  // the declared layout
  static_assert(
      policy::layout::LayoutPolicyLike<Type>,
      "Traits<F>::Layout must satisfy LayoutPolicyLike."
  );
};

// Field F's declared layout.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
using FieldLayoutT = typename ResolvedFieldLayout<EnumT, Traits, F>::Type;

// Detects whether field F has a kName: the name the .arow gives its data in
// (domain::layout::JointField). A field nobody supplies, such as ABA's
// kJointAcceleration, declares none, and SimAllocator's populate pass skips
// it.
template <typename EnumT, template <EnumT> class Traits, EnumT F>
concept FieldHasName = requires {
  { Traits<F>::kName } -> std::convertible_to<std::string_view>;
};

}  // namespace achilles::engine
