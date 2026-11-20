// Definitions for policy/ordering/list_ordering.hpp.

#include "policy/ordering/list_ordering.hpp"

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

std::vector<domain::layout::JointRef> CollectAttachments(
    std::span<const Archetype> tree, std::string_view list
) {
  std::vector<domain::layout::JointRef> links;
  std::size_t first_instance = 0;
  for (const Archetype& archetype : tree) {
    const std::size_t instances = archetype.root_parents.size();
    for (std::size_t i = 0; i < instances; ++i) {
      for (const domain::layout::JointAttachment& attachment :
           archetype.attachments) {
        if (attachment.list == list) {
          links.push_back({first_instance + i, attachment.joint});
        }
      }
    }
    first_instance += instances;
  }
  return links;
}

domain::topology::OrderingPlan BuildListPlan(
    std::span<const std::vector<domain::layout::JointRef>> lists,
    const domain::layout::JointLayout& link_layout,
    std::size_t lane_size
) {
  std::vector<std::size_t> segments(lists.size() + 1, 0);
  for (std::size_t k = 0; k < lists.size(); ++k) {
    segments[k + 1] = segments[k] + lists[k].size();
  }
  const std::size_t count = segments.back();
  const std::size_t padded = BaseOrdering::RoundUpToLane(count, lane_size);

  // Padding rows link to the link ordering's base row: always a valid,
  // seeded row to read, the same reasoning BuildFromLocalOrders gives for
  // defaulting a padding row's parent to its own base row.
  std::vector<std::size_t> link_rows(padded, link_layout.BaseRowIndex());
  std::vector<std::size_t> sorted_rows(count);
  std::vector<domain::layout::JointRef> entries(
      padded,
      domain::layout::JointRef{
          domain::layout::kNoParent, domain::layout::kNoParent
      }
  );
  for (std::size_t k = 0; k < lists.size(); ++k) {
    for (std::size_t j = 0; j < lists[k].size(); ++j) {
      const std::size_t row = segments[k] + j;
      link_rows[row] = link_layout.ToSorted(
          lists[k][j].instance_index, lists[k][j].joint_index
      );
      sorted_rows[row] = row;
      entries[row] = domain::layout::JointRef{k, j};
    }
  }
  // A list's entries are its JointLayout instance's joints, so the
  // instance offsets are the segment boundaries themselves (see
  // ListOrdering).
  return {
      std::move(link_rows),
      std::move(segments),
      std::move(sorted_rows),
      std::move(entries),
      lane_size
  };
}

}  // namespace achilles::policy::ordering
