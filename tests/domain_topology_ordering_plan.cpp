// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::topology::OrderingPlan: an ordering's planned rows, their
// sizing, and their round trip through the arena.
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <vector>
#include <xsimd/xsimd.hpp>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "policy/ordering/topological_ordering.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::topology::OrderingPlan;
using achilles::policy::ordering::TopologicalOrdering;

namespace {

constexpr std::size_t kNoParent = achilles::domain::layout::kNoParent;

Archetype MakeArchetype(
    bool is_root,
    const std::vector<std::size_t>& tree_structure,
    const std::vector<JointRef>& root_parents
) {
  return {"archetype", tree_structure, root_parents, is_root, {}};
}

}  // namespace

// ---------------------------------------------------------------------------

namespace {

// One root archetype, three instances of a 3-joint tree (joints 1 and 2
// both children of joint 0), lane_size 2. Consolidate lays it out one
// joint position at a time, each RoundUpToLane(3, 2) == 4 rows wide (3
// real + 1 padding): PaddedSize() == 12.
OrderingPlan BuildThreeInstancePlan() {
  static const std::vector<std::size_t> kTreeStructure = {kNoParent, 0, 0};
  static const std::vector<JointRef> kRootParents(
      3, JointRef{kNoParent, kNoParent}
  );
  std::vector<Archetype> tree = {
      MakeArchetype(true, kTreeStructure, kRootParents)
  };
  return TopologicalOrdering::Build(tree, 2);
}

}  // namespace

// A View must hold the base row and still end on a whole lane group.
TEST(OrderingPlan, ViewInstanceCountRoundsBaseRowUpToLaneMultiple) {
  OrderingPlan plan = BuildThreeInstancePlan();

  EXPECT_EQ(plan.Layout().PaddedSize(), 12U);
  EXPECT_EQ(plan.Layout().BaseRowIndex(), 12U);
  // BaseRowIndex() + 1 == 13, rounded up to lane_size 2 == 14.
  EXPECT_EQ(plan.ViewInstanceCount(), 14U);
}

// The topology covers only real + padding rows -- never the base row or
// the lane-rounding tail -- so a traversal never visits the base row as an
// ordinary target.
TEST(OrderingPlan, TopologySizeExcludesBaseRow) {
  OrderingPlan plan = BuildThreeInstancePlan();

  EXPECT_EQ(plan.Topology().Size(), plan.Layout().PaddedSize());
}

// Every real row round-trips through ToPhysical/ToSorted.
TEST(OrderingPlan, ToSortedInvertsToPhysical) {
  OrderingPlan plan = BuildThreeInstancePlan();
  JointLayout layout = plan.Layout();

  for (std::size_t row = 0; row < layout.PaddedSize(); ++row) {
    if (!layout.IsPadding(row)) {
      EXPECT_EQ(
          layout.ToSorted(
              layout.ToPhysical(row).instance_index,
              layout.ToPhysical(row).joint_index
          ),
          row
      ) << "row "
        << row;
    }
  }
}
