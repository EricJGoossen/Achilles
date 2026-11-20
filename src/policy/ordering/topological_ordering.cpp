// Definitions for policy/ordering/topological_ordering.hpp.

#include "policy/ordering/topological_ordering.hpp"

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

TopologicalOrdering::ChildrenCsr TopologicalOrdering::BuildChildrenCsr(
    std::span<const std::size_t> tree_structure
) {
  const std::size_t n = tree_structure.size();

  std::vector<std::size_t> offsets(n + 1, 0);
  for (std::size_t i = 0; i < n; ++i) {
    std::size_t p = tree_structure[i];
    if (p != domain::layout::kNoParent) {
      assert(
          p < n &&
          "BuildChildrenCsr: tree_structure[i] names an out-of-range parent."
      );
      ++offsets[p + 1];
    }
  }
  for (std::size_t p = 0; p < n; ++p) {
    offsets[p + 1] += offsets[p];
  }

  std::vector<std::size_t> cursor(offsets.begin(), offsets.end() - 1);
  std::vector<std::size_t> children(n);
  for (std::size_t i = 0; i < n; ++i) {
    std::size_t p = tree_structure[i];
    if (p != domain::layout::kNoParent) {
      children[cursor[p]++] = i;
    }
  }
  return {std::move(offsets), std::move(children)};
}

std::vector<std::size_t> TopologicalOrdering::SortTree(
    std::span<const std::size_t> tree_structure
) {
  const std::size_t n = tree_structure.size();
  auto [offsets, children] = BuildChildrenCsr(tree_structure);

  // BFS by level using two flat frontier buffers swapped level to level
  // (bounded by n, no per-level heap churn). One instance's own root seeds
  // the frontier -- interleaving across an archetype's many instances is
  // Consolidate's job, not this one's, since this runs once per archetype.
  std::vector<std::size_t> physical_to_sorted(n, domain::layout::kNoParent);
  std::vector<std::size_t> frontier;
  std::vector<std::size_t> next_frontier;
  frontier.reserve(n);
  next_frontier.reserve(n);

  std::size_t root_count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (tree_structure[i] == domain::layout::kNoParent) {
      frontier.push_back(i);
      ++root_count;
    }
  }
  assert(
      root_count == 1 &&
      "SortTree: tree_structure must be a single instance's tree -- exactly "
      "one joint (that instance's own root) may have no local parent."
  );

  std::size_t row = 0;
  std::size_t visited = 0;
  while (!frontier.empty()) {
    for (std::size_t physical : frontier) {
      physical_to_sorted[physical] = row++;
    }
    visited += frontier.size();

    next_frontier.clear();
    for (std::size_t physical : frontier) {
      for (std::size_t k = offsets[physical]; k < offsets[physical + 1]; ++k) {
        next_frontier.push_back(children[k]);
      }
    }
    frontier.swap(next_frontier);
  }

  assert(
      visited == n &&
      "SortTree: tree_structure is not a single tree reachable from its "
      "root -- a cycle or an unreachable joint was found."
  );

  return physical_to_sorted;
}

std::vector<std::size_t> TopologicalOrdering::ArchetypeDepths(
    std::span<const Archetype> tree
) {
  assert(
      std::count_if(
          tree.begin(),
          tree.end(),
          [](const Archetype& a) { return a.is_root_archetype; }
      ) == 1 &&
      "ArchetypeDepths: exactly one archetype must be flagged "
      "is_root_archetype."
  );

  std::vector<std::size_t> instance_offsets =
      BaseOrdering::InstanceOffsets(tree);

  enum class VisitState : uint8_t { kUnvisited, kInProgress, kDone };
  std::vector<VisitState> state(tree.size(), VisitState::kUnvisited);
  std::vector<std::size_t> depth(tree.size(), 0);

  auto Resolve = [&](auto&& self, std::size_t archetype) -> std::size_t {
    if (state[archetype] == VisitState::kDone) {
      return depth[archetype];
    }
    if (state[archetype] == VisitState::kInProgress) {
      return domain::layout::kNoParent;  // an archetype depends on itself,
                                         // directly or not
    }
    state[archetype] = VisitState::kInProgress;

    std::size_t result = 0;
    if (!tree[archetype].is_root_archetype) {
      std::size_t deepest_parent = 0;
      for (const domain::layout::JointRef& parent :
           tree[archetype].root_parents) {
        BaseOrdering::DecodedInstance target = BaseOrdering::DecodeInstance(
            instance_offsets, parent.instance_index
        );
        std::size_t parent_depth = self(self, target.archetype);
        if (parent_depth == domain::layout::kNoParent) {
          state[archetype] = VisitState::kDone;
          depth[archetype] = domain::layout::kNoParent;
          return domain::layout::kNoParent;
        }
        deepest_parent = std::max(deepest_parent, parent_depth);
      }
      result = deepest_parent + 1;
    }

    state[archetype] = VisitState::kDone;
    depth[archetype] = result;
    return result;
  };

  for (std::size_t a = 0; a < tree.size(); ++a) {
    Resolve(Resolve, a);
  }
  return depth;
}

domain::topology::OrderingPlan TopologicalOrdering::Build(
    std::span<const Archetype> tree, std::size_t lane_size
) {
  std::vector<std::size_t> depths = ArchetypeDepths(tree);
  assert(
      std::ranges::none_of(
          depths, [](std::size_t d) { return d == domain::layout::kNoParent; }
      ) &&
      "TopologicalOrdering::Build: an archetype (in)directly depends on "
      "itself -- e.g. two instances of one archetype attaching to each "
      "other -- which isn't supported."
  );

  // Dependency-shallower archetypes first, so a target archetype's block is
  // always placed before anything that attaches into it. std::sort, not
  // std::stable_sort: libstdc++'s stable_sort instantiates the deprecated
  // std::get_temporary_buffer internally. placement_order already starts
  // as 0..n-1 (via iota above), so breaking ties on the original index
  // reproduces the same stable order without it.
  std::vector<std::size_t> placement_order(tree.size());
  std::iota(placement_order.begin(), placement_order.end(), 0);
  std::ranges::sort(placement_order, [&](std::size_t a, std::size_t b) {
    if (depths[a] != depths[b]) {
      return depths[a] < depths[b];
    }
    return a < b;
  });

  std::vector<std::vector<std::size_t>> local_topo_orders(tree.size());
  for (std::size_t a = 0; a < tree.size(); ++a) {
    local_topo_orders[a] = SortTree(tree[a].tree_structure);
  }

  return BuildFromLocalOrders(
      tree, local_topo_orders, placement_order, lane_size
  );
}

}  // namespace achilles::policy::ordering
