// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::ordering::PairOrdering: one row per pair of a row
// ordering's rows a filter admits, each distinct and never parent with child.
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <utility>
#include <vector>
#include <xsimd/xsimd.hpp>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "domain/topology/pair_topology.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/memory/arena.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::topology::JointTopology;
using achilles::domain::topology::OrderingPlan;
using achilles::engine::allocation::PlanCopy;
using achilles::engine::memory::Arena;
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

namespace {

using achilles::domain::topology::PairTopology;
using achilles::policy::filter::PairFilterLike;
using achilles::policy::ordering::PairOrdering;

// Admits every pair: only PairOrdering's own structural rules apply.
struct AdmitAll {
  static std::size_t Key(const Archetype& /*archetype*/, std::size_t joint) {
    return joint;
  }
  static bool Admits(std::size_t /*a*/, std::size_t /*b*/) { return true; }
};
static_assert(PairFilterLike<AdmitAll>);

// Admits no pair that has joint 1 in it.
struct ExcludeJointOne {
  static std::size_t Key(const Archetype& /*archetype*/, std::size_t joint) {
    return joint;
  }
  static bool Admits(std::size_t a, std::size_t b) { return a != 1 && b != 1; }
};

// One instance of a root joint with four children: every child's row
// against every later child's, never against the root (their parent).
struct Star {
  std::vector<std::size_t> tree_structure = {kNoParent, 0, 0, 0, 0};
  std::vector<JointRef> root_parents = {JointRef{kNoParent, kNoParent}};
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };
};

// Every real pair of `plan`, as (source row, partner row) -- the rows of
// the row ordering the pairs were planned over.
std::vector<std::pair<std::size_t, std::size_t>> PairsOf(
    const OrderingPlan& plan, std::span<const std::size_t> partners
) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  const JointTopology sources = plan.Topology();
  for (std::size_t row = 0; row < sources.Size(); ++row) {
    if (partners[row] != PairTopology::kNoPartner) {
      pairs.emplace_back(sources[row], partners[row]);
    }
  }
  return pairs;
}

}  // namespace

static_assert(OrderingPolicyLike<PairOrdering<TopologicalOrdering, AdmitAll>>);

// Each pair once, never parent with child or a body with itself.
TEST(PairOrderingBuild, PairsEveryNonParentRowAboveTheSourceOnce) {
  Star star;
  constexpr std::size_t kLanes = 4;
  const OrderingPlan rows = TopologicalOrdering::Build(star.tree, kLanes);
  const OrderingPlan plan =
      PairOrdering<TopologicalOrdering, AdmitAll>::Build(star.tree, kLanes);
  Arena arena(4096, alignof(std::max_align_t));
  const auto allocated = PlanCopy::Into(arena, plan);

  const auto pairs = PairsOf(plan, allocated.partners);
  // C(4, 2) child pairs; the root pairs with none of its children.
  ASSERT_EQ(pairs.size(), 6U);
  const JointLayout layout = rows.Layout();
  const std::size_t root = layout.ToSorted(0, 0);
  for (const auto& [source, partner] : pairs) {
    EXPECT_LT(source, partner);
    EXPECT_NE(source, root);
    EXPECT_NE(partner, root);
    EXPECT_FALSE(layout.IsPadding(partner));
  }
  // One real pair per row: one row per pair, in the plan's one instance.
  EXPECT_EQ(plan.Layout().InstanceCount(), 1U);
  EXPECT_EQ(plan.Layout().InstanceOffsets().back(), 6U);
}

// A lane group shares one source, its partners lined up lane for lane.
TEST(
    PairOrderingBuild, EveryLaneOfAGroupSharesItsSourceAndLinesUpWithItsPartner
) {
  Star star;
  constexpr std::size_t kLanes = 4;
  const OrderingPlan plan =
      PairOrdering<TopologicalOrdering, AdmitAll>::Build(star.tree, kLanes);
  Arena arena(4096, alignof(std::max_align_t));
  const auto allocated = PlanCopy::Into(arena, plan);
  const JointTopology sources = plan.Topology();

  ASSERT_EQ(sources.Size() % kLanes, 0U);
  for (std::size_t group = 0; group < sources.Size() / kLanes; ++group) {
    bool any = false;
    for (std::size_t lane = 0; lane < kLanes; ++lane) {
      const std::size_t row = (group * kLanes) + lane;
      EXPECT_EQ(sources[row], sources[group * kLanes]);
      const std::size_t partner = allocated.partners[row];
      if (partner != PairTopology::kNoPartner) {
        any = true;
        EXPECT_EQ(partner % kLanes, lane);
        EXPECT_TRUE(plan.Layout().ToPhysical(row).instance_index == 0);
      } else {
        EXPECT_TRUE(plan.Layout().IsPadding(row));
      }
    }
    EXPECT_TRUE(any) << "a kept group has at least one real pair";
  }
}

// A pair the filter rejects gets no row at all.
TEST(PairOrderingBuild, DropsEveryPairTheFilterRulesOut) {
  Star star;
  const OrderingPlan rows = TopologicalOrdering::Build(star.tree, 4);
  const OrderingPlan plan =
      PairOrdering<TopologicalOrdering, ExcludeJointOne>::Build(star.tree, 4);
  Arena arena(4096, alignof(std::max_align_t));
  const auto allocated = PlanCopy::Into(arena, plan);

  const auto pairs = PairsOf(plan, allocated.partners);
  const std::size_t one = rows.Layout().ToSorted(0, 1);
  // C(3, 2): the children other than joint 1.
  ASSERT_EQ(pairs.size(), 3U);
  for (const auto& [source, partner] : pairs) {
    EXPECT_NE(source, one);
    EXPECT_NE(partner, one);
  }
}

// A parent and child alone make no pairs.
TEST(PairOrderingBuild, NoPairsGivesAnEmptyPlan) {
  std::vector<std::size_t> tree_structure = {kNoParent, 0};
  std::vector<JointRef> root_parents = {JointRef{kNoParent, kNoParent}};
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };
  // A parent and its child: never a pair.
  const OrderingPlan plan =
      PairOrdering<TopologicalOrdering, AdmitAll>::Build(tree, 4);
  EXPECT_EQ(plan.Topology().Size(), 0U);
  EXPECT_EQ(plan.Layout().InstanceOffsets().back(), 0U);
}
