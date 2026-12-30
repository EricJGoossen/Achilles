// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::ordering::ListOrdering: one row per attachment of each
// listed kind, each kind's rows one segment, each linked to its joint.
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>
#include <xsimd/xsimd.hpp>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointAttachment;
using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::topology::JointTopology;
using achilles::domain::topology::OrderingPlan;
using achilles::policy::ordering::ListTagLike;
using achilles::policy::ordering::TopologicalOrdering;

namespace {

// Exactly what ListTagLike requires: a list name.
struct ListTagArchetype {
  static constexpr std::string_view kListName = "list";
};
static_assert(ListTagLike<ListTagArchetype>);
static_assert(!ListTagLike<int>);

}  // namespace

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

using achilles::domain::topology::SegmentedTopology;
using achilles::policy::ordering::ListOrdering;
using achilles::policy::ordering::TopologyOfT;

struct Cameras {
  static constexpr std::string_view kListName = "camera";
};
struct Lights {
  static constexpr std::string_view kListName = "light";
};
using CamerasAndLights = ListOrdering<
    TopologicalOrdering,
    achilles::util::TypeList<Cameras, Lights>>;

// Two instances of a two-joint arm, each carrying a camera on its tip, a
// light on its base and a second camera on its base.
struct ArmsWithSensors {
  std::vector<std::size_t> tree_structure = {kNoParent, 0};
  std::vector<JointRef> root_parents = {
      JointRef{kNoParent, kNoParent}, JointRef{kNoParent, kNoParent}
  };
  std::vector<JointAttachment> attachments = {
      JointAttachment{"camera", 1, "tip_camera", {}},
      JointAttachment{"light", 0, "lamp", {}},
      JointAttachment{"camera", 0, "base_camera", {}},
  };
  std::vector<Archetype> tree = {Archetype(
      "archetype", tree_structure, root_parents, true, {}, {}, attachments
  )};
};

}  // namespace

static_assert(std::is_same_v<TopologyOfT<CamerasAndLights>, SegmentedTopology>);
static_assert(std::is_same_v<TopologyOfT<TopologicalOrdering>, JointTopology>);

// Each kind's rows are one segment, each linked to its own joint.
TEST(
    ListOrderingBuild, NumbersEachListsEntriesAsOneSegmentLinkedToTheirJoints
) {
  ArmsWithSensors arms;
  constexpr std::size_t kLanes = 4;
  const OrderingPlan joints = TopologicalOrdering::Build(arms.tree, kLanes);
  const OrderingPlan plan = CamerasAndLights::Build(arms.tree, kLanes);
  const JointLayout layout = plan.Layout();
  const JointTopology links = plan.Topology();

  // Four cameras, then two lights: two instances times each list's own.
  ASSERT_EQ(layout.InstanceCount(), 2U);
  EXPECT_EQ(layout.InstanceOffsets()[1], 4U);
  EXPECT_EQ(layout.InstanceOffsets()[2], 6U);
  // Instance by instance, in declaration order within each list.
  const JointLayout joint_layout = joints.Layout();
  EXPECT_EQ(links[0], joint_layout.ToSorted(0, 1));  // tip_camera, arm 0
  EXPECT_EQ(links[1], joint_layout.ToSorted(0, 0));  // base_camera, arm 0
  EXPECT_EQ(links[2], joint_layout.ToSorted(1, 1));
  EXPECT_EQ(links[3], joint_layout.ToSorted(1, 0));
  EXPECT_EQ(links[4], joint_layout.ToSorted(0, 0));  // lamp, arm 0
  EXPECT_EQ(links[5], joint_layout.ToSorted(1, 0));
  // Padded to the lane width, the padding linked to the base row.
  ASSERT_EQ(links.Size() % kLanes, 0U);
  for (std::size_t row = 6; row < links.Size(); ++row) {
    EXPECT_TRUE(layout.IsPadding(row));
    EXPECT_EQ(links[row], joint_layout.BaseRowIndex());
  }
}

// A scene with no attachments has no list rows.
TEST(ListOrderingBuild, NoEntriesGivesNoRows) {
  std::vector<std::size_t> tree_structure = {kNoParent};
  std::vector<JointRef> root_parents = {JointRef{kNoParent, kNoParent}};
  std::vector<Archetype> tree = {
      MakeArchetype(true, tree_structure, root_parents)
  };
  const OrderingPlan plan = CamerasAndLights::Build(tree, 4);
  EXPECT_EQ(plan.Topology().Size(), 0U);
}
