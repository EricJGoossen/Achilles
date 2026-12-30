// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every ordering policy derives from, and its concept.
// Doc: docs/code/policy_ordering_base_ordering.md

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::ordering {

using domain::archetype::Archetype;

// One archetype's own local joint ordering, with what Consolidate needs to
// place and wire up its block: TopologicalOrdering's sorted, LinearOrdering's
// the identity.
// Example: LocalOrder{order, a.root_parents, a.is_root_archetype}
struct LocalOrder {
  // Local joint -> sorted local position, dense over [0, k), shared by every
  // instance, so Consolidate can interleave them.
  std::span<const std::size_t> local_topo_order;
  // Its Archetype::root_parents; ignored for the root archetype.
  std::span<const domain::layout::JointRef> root_parents;
  bool is_root_archetype = false;  // whether it's the scene
};

// Guarantees P is an ordering: an empty type whose Build(archetypes,
// lane_size) plans which rows exist, their order and padding. The policy that
// knows what its order means implements it, so a new ordering is a new
// policy, not a branch in one builder.
template <typename P>
concept OrderingPolicyLike =
    std::is_empty_v<P> &&
    requires(std::span<const Archetype> tree, std::size_t lane_size) {
      {
        P::Build(tree, lane_size)
      } -> std::same_as<domain::topology::OrderingPlan>;
    };

// What the orderings share: instance numbering helpers, and the tree
// orderings' consolidation of every archetype's local order into one padded
// row space. Never used polymorphically.
// Example: struct TopologicalOrdering : public BaseOrdering { ... };
class BaseOrdering {
 public:
  // `count` rounded up to a whole number of lane groups.
  //
  // count: the rows.
  // lane_size: the lane width.
  // Returns: the rounded count.
  // Example: std::size_t padded = RoundUpToLane(instances, lane_size);
  static constexpr std::size_t RoundUpToLane(
      std::size_t count, std::size_t lane_size
  ) {
    return (count + lane_size - 1) / lane_size * lane_size;
  }

  // Prefix sums of each archetype's instance count, in order: offsets[a] is
  // archetype a's first global instance, offsets.back() the total. What decodes
  // a JointRef::instance_index back to its archetype.
  //
  // T: anything with root_parents, such as Archetype or LocalOrder.
  // archetypes: every archetype, in order.
  // Returns: archetypes.size() + 1 offsets.
  // Example: auto offsets = InstanceOffsets(std::span(archetypes));
  template <typename T>
  static std::vector<std::size_t> InstanceOffsets(std::span<const T> archetypes
  ) {
    std::vector<std::size_t> offsets(archetypes.size() + 1, 0);
    for (std::size_t a = 0; a < archetypes.size(); ++a) {
      offsets[a + 1] = offsets[a] + archetypes[a].root_parents.size();
    }
    return offsets;
  }

  // A global instance, as its archetype and its instance within that archetype.
  // Example: auto [archetype, local] = DecodeInstance(offsets, global);
  struct DecodedInstance {
    std::size_t archetype;       // index into the archetypes
    std::size_t local_instance;  // instance within that archetype
  };

  // Which archetype a global instance belongs to.
  //
  // instance_offsets: InstanceOffsets' prefix sums.
  // global_instance: the instance.
  // Returns: its archetype and local instance.
  // Requires: global_instance < instance_offsets.back().
  // Example: auto decoded = DecodeInstance(offsets, ref.instance_index);
  static DecodedInstance DecodeInstance(
      std::span<const std::size_t> instance_offsets, std::size_t global_instance
  );

 protected:
  // Every archetype's block laid out in one row space, both ways round, plus
  // each instance's resolved external parent row.
  // Example: ConsolidatedOrder order = Consolidate(locals, placement, lanes);
  struct ConsolidatedOrder {
    // Per archetype, per (instance * k + local joint): its sorted row.
    std::vector<std::vector<std::size_t>> physical_to_sorted;
    // Per archetype, per instance: its external parent's row, or kNoParent
    // for the root archetype (Build substitutes the base row).
    std::vector<std::vector<std::size_t>> root_parent_rows;
    // Per row: the joint there, or {kNoParent, kNoParent} for padding.
    std::vector<domain::layout::JointRef> sorted_to_physical;
    // Rows across every block: a lane_size multiple, as each block is.
    std::size_t padded_size = 0;
  };

  // Lays every archetype's instances out back to back: each gets a block of its
  // joints times its lane-rounded instance count, placed in `placement_order`,
  // instance i's joint at local position p at the block's row
  // p * padded_count + i -- so a lane group never straddles two archetypes.
  // Also resolves each instance's external parent to a row.
  //
  // archetypes: each archetype's local order, in archetype order.
  // placement_order: the order to place their blocks in.
  // lane_size: the lane width.
  // Returns: the consolidated order.
  // Example: auto order = Consolidate(locals, placement, lane_size);
  static ConsolidatedOrder Consolidate(
      std::span<const LocalOrder> archetypes,
      std::span<const std::size_t> placement_order,
      std::size_t lane_size
  );

  // Both tree orderings' Build: consolidates every archetype's local order and
  // resolves each row's parent -- interior joints from their tree_structure,
  // each instance's root from its external parent or the base row. Padding rows
  // also point at the base row.
  //
  // tree: every archetype.
  // local_topo_orders: each archetype's local joint order.
  // placement_order: the order to place their blocks in.
  // lane_size: the lane width.
  // Returns: the plan.
  // Requires: the result is forward- and batch-safe.
  // Example: return BuildFromLocalOrders(tree, orders, placement, lane_size);
  static domain::topology::OrderingPlan BuildFromLocalOrders(
      std::span<const Archetype> tree,
      std::span<const std::vector<std::size_t>> local_topo_orders,
      std::span<const std::size_t> placement_order,
      std::size_t lane_size
  );
};

namespace detail {
// A policy's declared Topology, for TopologyOfT to detect.
template <typename Policy>
using DeclaredTopology = typename Policy::Topology;
}  // namespace detail

// The topology type an ordering's rows come with: JointTopology, unless the
// policy declares another, such as a list ordering's SegmentedTopology.
template <typename Policy>
using TopologyOfT = util::DetectedOrT<
    domain::topology::JointTopology,
    detail::DeclaredTopology,
    Policy>;

}  // namespace achilles::policy::ordering
