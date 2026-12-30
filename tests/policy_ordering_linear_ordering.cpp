// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::ordering::LinearOrdering: rows in tree order, unsorted,
// lane-padded -- the default for a field no tree pass reads.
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
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::topology::OrderingPlan;
using achilles::policy::ordering::LinearOrdering;
using achilles::policy::ordering::OrderingPolicyLike;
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

static_assert(OrderingPolicyLike<LinearOrdering>);

// Same scrambled chain as LinearizesAScrambledChain, but under
// LinearOrdering: no sort at all, so ToSorted is the identity permutation
// -- joint 0 keeps sorted position 0 even though its true parent (joint 2)
// hasn't been assigned a row yet. IsForwardSafe() catches exactly this.
TEST(LinearOrderingSingleArchetype, LeavesJointOrderUntouched) {
  std::vector<std::size_t> tree_structure = {2, kNoParent, 1};
  std::vector<JointRef> root_parents = {JointRef{kNoParent, kNoParent}};
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };

  OrderingPlan plan = LinearOrdering::Build(tree, 1);
  JointLayout layout = plan.Layout();

  EXPECT_EQ(layout.ToSorted(0, 0), 0U);
  EXPECT_EQ(layout.ToSorted(0, 1), 1U);
  EXPECT_EQ(layout.ToSorted(0, 2), 2U);
  EXPECT_FALSE(plan.Topology().IsForwardSafe());
}

// Same two-archetype dependency as PlacesShallowerDepthArchetypesFirst, but
// under LinearOrdering: archetypes keep `tree`'s own order regardless of
// which one depends on which, so the dependent archetype (tree index 0)
// keeps the *smaller* row range even though it points at the archetype
// placed after it.
TEST(LinearOrderingMultipleArchetypes, KeepsTreeOrderRegardlessOfDependency) {
  std::vector<std::size_t> dependent_tree = {kNoParent};
  std::vector<JointRef> dependent_roots = {JointRef{1, 0}};

  std::vector<std::size_t> root_tree = {kNoParent};
  std::vector<JointRef> root_roots = {JointRef{kNoParent, kNoParent}};

  std::vector<Archetype> tree = {
      MakeArchetype(false, dependent_tree, dependent_roots),
      MakeArchetype(true, root_tree, root_roots)
  };

  OrderingPlan plan = LinearOrdering::Build(tree, 1);
  JointLayout layout = plan.Layout();

  EXPECT_LT(layout.ToSorted(0, 0), layout.ToSorted(1, 0));
  EXPECT_FALSE(plan.Topology().IsForwardSafe());
}

// Padding still applies under LinearOrdering exactly as it does under
// TopologicalOrdering -- Consolidate's lane-rounding is policy-agnostic.
TEST(LinearOrderingSingleArchetype, StillPadsToLaneMultiple) {
  std::vector<std::size_t> tree_structure = {kNoParent};
  std::vector<JointRef> root_parents(3, JointRef{kNoParent, kNoParent});
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };

  OrderingPlan plan = LinearOrdering::Build(tree, 4);
  JointLayout layout = plan.Layout();

  EXPECT_EQ(layout.PaddedSize(), 4U);
  EXPECT_TRUE(layout.IsPadding(3));
}

// Same as StillPadsToLaneMultiple above, at lane_size 32 -- see
// TopologicalOrderingSingleArchetype.PadsToLaneMultipleOfThirtyTwo for why
// (testing.md 9.4: lane sizes 4, 8, and 32 must all be exercised).
TEST(LinearOrderingSingleArchetype, PadsToLaneMultipleOfThirtyTwo) {
  std::vector<std::size_t> tree_structure = {kNoParent};
  std::vector<JointRef> root_parents(5, JointRef{kNoParent, kNoParent});
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };

  OrderingPlan plan = LinearOrdering::Build(tree, 32);
  JointLayout layout = plan.Layout();

  ASSERT_EQ(layout.PaddedSize(), 32U);
  for (std::size_t i = 0; i < 5; ++i) {
    EXPECT_FALSE(layout.IsPadding(i));
  }
  for (std::size_t i = 5; i < 32; ++i) {
    EXPECT_TRUE(layout.IsPadding(i));
  }
}

// Rows can't be padded to a lane width of zero.
TEST(LinearOrderingBuildPrecondition, DiesOnZeroLaneSize) {
  std::vector<std::size_t> tree_structure = {kNoParent};
  std::vector<JointRef> root_parents = {JointRef{kNoParent, kNoParent}};
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };

  EXPECT_DEATH(LinearOrdering::Build(tree, 0), "lane_size must be positive");
}
