// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for engine/spec/field_binding.hpp, checked against
// its concept. Compile-time only.
#include "algorithms/sim_types.hpp"
#include "engine/spec/field_binding.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/indexing/row_indexing.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/ordering/linear_ordering.hpp"

using achilles::engine::spec::FieldBindingLike;

namespace {

// Exactly what FieldBindingLike requires: the five policies a field binds,
// each a real policy of its kind, and an Assembler that fits the Layout.
struct FieldBindingArchetype {
  using Layout = achilles::policy::layout::PlanarLayout;
  using Assembler = achilles::algorithms::Vector3Assembler<float>;
  using Indexing = achilles::policy::indexing::RowIndexing;
  using Buffering = achilles::policy::buffering::SingleBuffering;
  using Ordering = achilles::policy::ordering::LinearOrdering;
};
static_assert(FieldBindingLike<FieldBindingArchetype>);

// A Buffering that isn't a buffering policy fails it.
struct BadBufferingBinding : FieldBindingArchetype {
  using Buffering = int;
};
static_assert(!FieldBindingLike<BadBufferingBinding>);

}  // namespace
