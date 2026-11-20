// Definitions for policy/ordering/linear_ordering.hpp.

#include "policy/ordering/linear_ordering.hpp"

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

domain::topology::OrderingPlan LinearOrdering::Build(
    std::span<const Archetype> tree, std::size_t lane_size
) {
  // No sort, no archetype reordering -- every instance stands alone, so
  // there's nothing to push later than anything else for.
  std::vector<std::vector<std::size_t>> local_topo_orders(tree.size());
  for (std::size_t a = 0; a < tree.size(); ++a) {
    std::vector<std::size_t> identity(tree[a].tree_structure.size());
    std::iota(identity.begin(), identity.end(), 0);
    local_topo_orders[a] = std::move(identity);
  }

  std::vector<std::size_t> placement_order(tree.size());
  std::iota(placement_order.begin(), placement_order.end(), 0);

  return BuildFromLocalOrders(
      tree, local_topo_orders, placement_order, lane_size
  );
}

}  // namespace achilles::policy::ordering
