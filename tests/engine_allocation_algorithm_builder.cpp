// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::allocation::detail::AlgorithmBuilder: one Algorithm's lane
// and alignment needs and its exact arena budget. Building its View is
// covered end to end through SimAllocator
// (engine_allocation_sim_allocator.cpp).
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "engine/allocation/algorithm_builder.hpp"
#include "engine/allocation/field_builder.hpp"
#include "engine/allocation/topology_builder.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "support/toy_field.hpp"
#include "util/tmp.hpp"

using achilles::engine::allocation::detail::AlgorithmBuilder;
using achilles::engine::allocation::detail::BuildPlanMap;
using achilles::engine::allocation::detail::FieldBuilder;
using achilles::engine::allocation::detail::MeasureSlotSet;
using achilles::policy::ordering::LinearOrdering;
using achilles::test_support::MakeToyArchetype;
using achilles::test_support::ToyAlgorithm;
using achilles::test_support::ToyField;
using achilles::test_support::ToyFieldTraits;

namespace {

using Builder = AlgorithmBuilder<ToyAlgorithm>;
using Position = FieldBuilder<ToyField, ToyFieldTraits, ToyField::kPosition>;

}  // namespace

// The Algorithm needs the most lanes and alignment any field needs.
TEST(AlgorithmBuilder, NeedsItsWidestFieldsLanesAndAlignment) {
  EXPECT_EQ(Builder::RequiredLaneSize(), Position::LaneCount());
  EXPECT_EQ(Builder::RequiredAlignment(), Position::Alignment());
}

// The budget is every field's: two unshared fields, each counted.
TEST(AlgorithmBuilder, MeasuresEveryFieldsBytes) {
  const std::array archetypes = {MakeToyArchetype(5)};
  const auto plans =
      BuildPlanMap<achilles::util::TypeList<LinearOrdering>>::Build(
          archetypes, Builder::RequiredLaneSize()
      );
  MeasureSlotSet counted;
  const std::size_t rows = Position::RowCountFor(plans);
  const std::size_t one =
      Position::RegionBytes(rows, {}) + Position::Alignment() - 1;
  EXPECT_EQ(Builder::MeasureExact(counted, plans), 2 * one);
}
