// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/engine/allocation/plan_copy.hpp.
#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/memory/arena.hpp"
#include "policy/ordering/topological_ordering.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::topology::OrderingPlan;
using achilles::engine::allocation::PlanCopy;
using achilles::engine::memory::Arena;
using achilles::policy::ordering::TopologicalOrdering;

namespace {

constexpr std::size_t kNoParent = achilles::domain::layout::kNoParent;

// One root archetype, three instances of a 3-joint tree (joints 1 and 2
// both children of joint 0), lane_size 2.
OrderingPlan BuildThreeInstancePlan() {
  const std::vector<std::size_t> tree_structure = {kNoParent, 0, 0};
  const std::vector<JointRef> root_parents(3, JointRef{kNoParent, kNoParent});
  std::vector<Archetype> tree = {
      Archetype("archetype", tree_structure, root_parents, true, {})
  };
  return TopologicalOrdering::Build(tree, 2);
}

}  // namespace

// Into copies the plan into the Arena: the copied views answer exactly what
// the plan's own views do, and fit the budget Bytes promised (Arena asserts
// on overflow).
TEST(PlanCopy, IntoMatchesThePlansOwnViews) {
  OrderingPlan plan = BuildThreeInstancePlan();
  Arena arena(PlanCopy::Bytes(plan), alignof(std::size_t));

  PlanCopy::Allocated allocated = PlanCopy::Into(arena, plan);
  JointLayout expected = plan.Layout();

  ASSERT_EQ(allocated.topology.Size(), plan.Topology().Size());
  for (std::size_t row = 0; row < allocated.topology.Size(); ++row) {
    EXPECT_EQ(allocated.topology[row], plan.Topology()[row]) << "row " << row;
    EXPECT_EQ(allocated.layout.IsPadding(row), expected.IsPadding(row));
  }
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      EXPECT_EQ(allocated.layout.ToSorted(i, j), expected.ToSorted(i, j));
    }
  }
}

// An empty plan (a list ordering with no entries) needs no Arena space:
// Bytes skips an empty array's alignment slack, as Into skips copying it.
TEST(PlanCopy, AnEmptyPlanNeedsNoBytes) {
  const OrderingPlan plan({}, {}, {}, {}, 2);
  EXPECT_EQ(PlanCopy::Bytes(plan), 0U);
}
