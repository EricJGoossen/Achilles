// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The sim clock: its fields, their traits and its view.

#pragma once

#include <cstdint>

#include "algorithms/shared_slots.hpp"
#include "domain/clock/sim_clock.hpp"
#include "engine/algorithm.hpp"
#include "engine/assembly/assembler.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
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

namespace achilles::algorithms::clock {

// The clock's one field.
enum class ClockField : std::uint8_t {
  kClock,  // the one domain::SimClock

  kCount
};
static_assert(engine::spec::FieldEnumLike<ClockField>);

// How each ClockField is stored (the specializations below).
// Example: ClockFieldTraits<ClockField::kClock>::SharedAs
template <ClockField F>
struct ClockFieldTraits;

// One value for the whole sim, shared so anything needing the time reads this
// block.
// Example: auto clock = view.Field<ClockField::kClock>();
template <>
struct ClockFieldTraits<ClockField::kClock> {
  using Assembler = engine::assembly::LeafAssembler<domain::clock::SimClock>;
  using SharedAs = SimClockSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  using Indexing = policy::indexing::GlobalIndexing;
};
static_assert(engine::spec::FieldTraitsLike<ClockField, ClockFieldTraits>);

// The clock's View.
using ClockView = engine::view::ViewFactory<ClockField, ClockFieldTraits>;
static_assert(engine::spec::ViewLike<ClockView, ClockField>);

// The clock, as hosted (registry.hpp).
using ClockAlgorithm = engine::Algorithm<ClockField, ClockFieldTraits>;
static_assert(engine::AlgorithmLike<ClockAlgorithm>);

}  // namespace achilles::algorithms::clock
