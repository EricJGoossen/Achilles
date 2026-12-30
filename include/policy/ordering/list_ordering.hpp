// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One row per list entry, each linked to a row of another ordering.

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::ordering {

// Every attachment whose list is `list`, as the joint it's on: archetype by
// archetype, instance by instance, in each archetype's declaration order --
// the order ListOrdering numbers its rows in.
//
// tree: every archetype.
// list: the kind's kListName.
// Returns: each entry's joint.
// Example: auto encoders = CollectAttachments(tree, "encoder");
std::vector<domain::layout::JointRef> CollectAttachments(
    std::span<const Archetype> tree, std::string_view list
);

// Every ListOrdering's plan: one row per entry of each list, list by list,
// each linked to its joint's row in `link_layout`. List k is segment k of the
// topology and instance k of the layout. Padding rows, after every list, link
// to the link ordering's base row.
//
// lists: each list's entries, as joints.
// link_layout: the link ordering's layout.
// lane_size: the lane width.
// Returns: the plan.
// Example: return BuildListPlan(lists, link_plan.Layout(), lane_size);
domain::topology::OrderingPlan BuildListPlan(
    std::span<const std::vector<domain::layout::JointRef>> lists,
    const domain::layout::JointLayout& link_layout,
    std::size_t lane_size
);

// Guarantees Tag names a list: its kListName.
template <typename Tag>
concept ListTagLike = requires {
  { Tag::kListName } -> std::convertible_to<std::string_view>;
};

// Rows that aren't joints: one per attachment declared under each of Lists'
// kListName, list by list, padded to a lane multiple. Each list is one
// segment of the topology, so a pass can walk one list alone
// (SegmentTraversal). Each row's entry is its link: its joint's row in
// LinkOrdering, handed as a pass's source index. Plans LinkOrdering again to
// find those rows, since Build is a pure function of the archetypes.
// Example: using Ordering = ListOrdering<TopologicalOrdering, AttachmentKinds>;
template <OrderingPolicyLike LinkOrdering, typename Lists>
struct ListOrdering;

// ListOrdering over the lists Tags... name.
template <OrderingPolicyLike LinkOrdering, ListTagLike... Tags>
  requires(sizeof...(Tags) > 0)
struct ListOrdering<LinkOrdering, util::TypeList<Tags...>> {
  // Its rows come in segments, one per list -- the only topology that
  // carries them (see TopologyOfT). List k is instance k of its JointLayout,
  // its entries in order, so the layout's instance offsets are the segment
  // boundaries.
  using Topology = domain::topology::SegmentedTopology;

  // Plans every list's rows against LinkOrdering's own plan.
  //
  // tree: every archetype.
  // lane_size: the lane width.
  // Returns: the plan.
  // Example: OrderingPlan plan = Ordering::Build(archetypes, 8);
  static domain::topology::OrderingPlan Build(
      std::span<const Archetype> tree, std::size_t lane_size
  ) {
    const domain::topology::OrderingPlan link_plan =
        LinkOrdering::Build(tree, lane_size);
    const std::vector<std::vector<domain::layout::JointRef>> lists = {
        CollectAttachments(tree, Tags::kListName)...
    };
    return BuildListPlan(lists, link_plan.Layout(), lane_size);
  }
};

}  // namespace achilles::policy::ordering
