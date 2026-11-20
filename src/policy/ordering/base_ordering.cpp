// Definitions for policy/ordering/base_ordering.hpp: the consolidation
// every tree ordering shares.

#include "policy/ordering/base_ordering.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "policy/ordering/base_ordering.hpp"

namespace achilles::policy::ordering {

BaseOrdering::DecodedInstance BaseOrdering::DecodeInstance(
    std::span<const std::size_t> instance_offsets, std::size_t global_instance
) {
  assert(global_instance < instance_offsets.back());
  auto it = std::upper_bound(
      instance_offsets.begin(), instance_offsets.end(), global_instance
  );
  std::size_t archetype =
      static_cast<std::size_t>(it - instance_offsets.begin()) - 1;
  return {archetype, global_instance - instance_offsets[archetype]};
}

domain::topology::OrderingPlan BaseOrdering::BuildFromLocalOrders(
    std::span<const Archetype> tree,
    std::span<const std::vector<std::size_t>> local_topo_orders,
    std::span<const std::size_t> placement_order,
    std::size_t lane_size
) {
  std::vector<LocalOrder> locals(tree.size());
  for (std::size_t a = 0; a < tree.size(); ++a) {
    locals[a] = LocalOrder{
        local_topo_orders[a], tree[a].root_parents, tree[a].is_root_archetype
    };
  }

  ConsolidatedOrder consolidated =
      Consolidate(locals, placement_order, lane_size);

  // No dedicated sink row: a padding row's own parent index is never read
  // back by anything real (see the assignment loop below -- both the
  // interior-joint and root-resolution branches only ever address real
  // instances, 0..n-1, never the padded tail), so there's nothing to
  // protect it from. Defaulting it to the base row is just "any valid,
  // already-seeded row" -- one fewer reserved slot than inventing a
  // separate scratch row for a case nothing ever reads.
  std::size_t base_row = consolidated.padded_size;
  std::vector<std::size_t> parents(consolidated.padded_size, base_row);

  for (std::size_t a = 0; a < tree.size(); ++a) {
    std::span<const std::size_t> tree_structure = tree[a].tree_structure;
    std::size_t k = tree_structure.size();
    std::size_t n = tree[a].root_parents.size();

    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = 0; j < k; ++j) {
        std::size_t row = consolidated.physical_to_sorted[a][i * k + j];
        std::size_t local_parent = tree_structure[j];

        if (local_parent == domain::layout::kNoParent) {
          std::size_t resolved = consolidated.root_parent_rows[a][i];
          parents[row] =
              (resolved == domain::layout::kNoParent) ? base_row : resolved;
        } else {
          parents[row] =
              consolidated.physical_to_sorted[a][i * k + local_parent];
        }
      }
    }
  }

  // Flatten physical_to_sorted (archetype, then instance-major joint) into
  // one array indexed by global instance: archetype a's instances are
  // global instances instance_offsets[a]..., in archetype order, so
  // concatenating the per-archetype arrays in that same order lines up.
  std::vector<std::size_t> instance_offsets = {0};
  std::vector<std::size_t> sorted_rows;
  for (std::size_t a = 0; a < tree.size(); ++a) {
    std::size_t k = tree[a].tree_structure.size();
    for (std::size_t i = 0; i < tree[a].root_parents.size(); ++i) {
      instance_offsets.push_back(instance_offsets.back() + k);
    }
    sorted_rows.insert(
        sorted_rows.end(),
        consolidated.physical_to_sorted[a].begin(),
        consolidated.physical_to_sorted[a].end()
    );
  }
  domain::topology::OrderingPlan plan{
      std::move(parents),
      std::move(instance_offsets),
      std::move(sorted_rows),
      std::move(consolidated.sorted_to_physical),
      lane_size
  };
  // Checked here rather than by every JointTopology: these rows are
  // parents in their own row space, which is the only case where sharing a
  // lane group with your source is a hazard (a batched TreeTraversal would
  // read a parent its own group is still writing).
  assert(
      plan.Topology().IsBatchSafe() &&
      "A parent and child joint land in the same SIMD batch -- the "
      "topological sort must pad each dependency level to a multiple "
      "of lane_size so batching never crosses a parent/child edge."
  );
  return plan;
}

BaseOrdering::ConsolidatedOrder BaseOrdering::Consolidate(
    std::span<const LocalOrder> archetypes,
    std::span<const std::size_t> placement_order,
    std::size_t lane_size
) {
  assert(lane_size > 0 && "Ordering::Consolidate: lane_size must be positive.");
  assert(placement_order.size() == archetypes.size());

  std::vector<std::size_t> instance_offsets = InstanceOffsets(archetypes);

  // Every archetype's block, sized by its own joint count times its own
  // lane-rounded instance count, placed back to back in whatever order
  // `placement_order` gives -- TopologicalOrdering places dependency-
  // shallower archetypes first (see ArchetypeDepths); LinearOrdering
  // doesn't reorder them at all.
  std::vector<std::size_t> block_offset(archetypes.size());
  std::size_t running_total = 0;
  for (std::size_t a : placement_order) {
    block_offset[a] = running_total;
    std::size_t padded_instances =
        RoundUpToLane(archetypes[a].root_parents.size(), lane_size);
    running_total += archetypes[a].local_topo_order.size() * padded_instances;
  }

  auto GlobalRow = [&](std::size_t archetype,
                       std::size_t instance,
                       std::size_t local_joint) {
    const LocalOrder& local = archetypes[archetype];
    assert(local_joint < local.local_topo_order.size());
    std::size_t padded_instances =
        RoundUpToLane(local.root_parents.size(), lane_size);
    return block_offset[archetype] +
           local.local_topo_order[local_joint] * padded_instances + instance;
  };

  ConsolidatedOrder out;
  out.padded_size = running_total;
  out.physical_to_sorted.resize(archetypes.size());
  out.root_parent_rows.resize(archetypes.size());
  out.sorted_to_physical.assign(
      running_total,
      domain::layout::JointRef{
          domain::layout::kNoParent, domain::layout::kNoParent
      }
  );

  for (std::size_t a = 0; a < archetypes.size(); ++a) {
    const LocalOrder& local = archetypes[a];
    std::size_t n = local.root_parents.size();
    std::size_t k = local.local_topo_order.size();

    out.physical_to_sorted[a].resize(n * k);
    out.root_parent_rows[a].resize(n);

    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = 0; j < k; ++j) {
        std::size_t row = GlobalRow(a, i, j);
        out.physical_to_sorted[a][i * k + j] = row;
        out.sorted_to_physical[row] =
            domain::layout::JointRef{instance_offsets[a] + i, j};
      }

      if (local.is_root_archetype) {
        out.root_parent_rows[a][i] = domain::layout::kNoParent;
        continue;
      }

      const domain::layout::JointRef& parent = local.root_parents[i];
      DecodedInstance target =
          DecodeInstance(instance_offsets, parent.instance_index);
      out.root_parent_rows[a][i] = GlobalRow(
          target.archetype, target.local_instance, parent.joint_index
      );
    }
  }

  return out;
}

}  // namespace achilles::policy::ordering
