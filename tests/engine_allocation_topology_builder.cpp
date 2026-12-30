// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::allocation::detail's topology builders: the exact arena
// budget a field takes, counted once per shared slot, and one plan and
// topology per ordering.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "engine/allocation/field_builder.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/allocation/topology_builder.hpp"
#include "engine/binding.hpp"
#include "engine/memory/arena.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "support/toy_buffered_field.hpp"
#include "support/toy_field.hpp"
#include "util/tmp.hpp"

using achilles::engine::SlotId;
using achilles::engine::allocation::PlanCopy;
using achilles::engine::allocation::detail::BuildPlanMap;
using achilles::engine::allocation::detail::BuildTopologyTuple;
using achilles::engine::allocation::detail::FieldBuilder;
using achilles::engine::allocation::detail::MeasureField;
using achilles::engine::allocation::detail::MeasureSlotSet;
using achilles::engine::memory::Arena;
using achilles::policy::ordering::LinearOrdering;
using achilles::test_support::MakeToyArchetype;
using achilles::test_support::ToyBufferedField;
using achilles::test_support::ToyBufferedFieldTraits;
using achilles::test_support::ToyField;
using achilles::test_support::ToyFieldTraits;

namespace {

using Orderings = achilles::util::TypeList<LinearOrdering>;
constexpr std::size_t kLanes = 4;

}  // namespace

// One plan per ordering, keyed by its SlotId, as FieldBuilder looks it up.
TEST(BuildPlanMap, PlansEachOrderingUnderItsSlotId) {
  const std::array archetypes = {MakeToyArchetype(3)};
  const auto plans = BuildPlanMap<Orderings>::Build(archetypes, kLanes);
  ASSERT_EQ(plans.size(), 1U);
  EXPECT_TRUE(plans.contains(SlotId<LinearOrdering>()));
}

// A field's budget is its region plus worst-case alignment slack; a shared
// slot already counted adds nothing, as Carve carves it once.
TEST(MeasureField, CountsASharedSlotOnce) {
  const std::array archetypes = {MakeToyArchetype(3)};
  const auto plans = BuildPlanMap<Orderings>::Build(archetypes, kLanes);
  using Command = FieldBuilder<
      ToyBufferedField,
      ToyBufferedFieldTraits,
      ToyBufferedField::kCommand>;
  MeasureSlotSet counted;
  const std::size_t first = MeasureField<
      ToyBufferedField,
      ToyBufferedFieldTraits,
      ToyBufferedField::kCommand>(counted, plans);
  EXPECT_EQ(
      first,
      Command::RegionBytes(Command::RowCountFor(plans), {}) +
          Command::Alignment() - 1
  );
  EXPECT_EQ(
      (MeasureField<
          ToyBufferedField,
          ToyBufferedFieldTraits,
          ToyBufferedField::kCommand>(counted, plans)),
      0U
  );
  // An unshared field counts every time.
  EXPECT_GT(
      (MeasureField<ToyField, ToyFieldTraits, ToyField::kPosition>(
          counted, plans
      )),
      0U
  );
}

// The topology tuple holds each ordering's topology and layout, copied into
// the arena from its plan.
TEST(BuildTopologyTuple, CopiesEachPlanIntoTheArena) {
  const std::array archetypes = {MakeToyArchetype(3)};
  const auto plans = BuildPlanMap<Orderings>::Build(archetypes, kLanes);
  const auto& plan = plans.at(SlotId<LinearOrdering>());
  Arena arena(PlanCopy::Bytes(plan), 64);
  const auto slots = BuildTopologyTuple<Orderings>::Build(plans, arena);
  const auto& slot = std::get<0>(slots);
  EXPECT_EQ(slot.topology.Size(), plan.Topology().Size());
  EXPECT_EQ(slot.layout.PaddedSize(), plan.Layout().PaddedSize());
  EXPECT_EQ(slot.layout.InstanceCount(), 3U);
}
