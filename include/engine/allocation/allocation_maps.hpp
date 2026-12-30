// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The maps a sim's build keeps per ordering plan and per shared slot.

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"
#include "domain/topology/pair_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "engine/algorithm.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/binding.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/memory/arena.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/step_contract.hpp"
#include "engine/view/view.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::allocation {

using domain::archetype::Archetype;

namespace detail {

// One OrderingPlan per distinct ordering some hosted field names, keyed by
// SlotId<Policy>(): a distinct address per type. Each field's row order comes
// from its own Traits<F>::Ordering alone. Scratch: the plans die with the
// SimAllocator, after BuildTopologies copies what persists into the arena.
using PlanMap = std::unordered_map<const void*, domain::topology::OrderingPlan>;

// Where one shared slot was carved, and the policies it was carved with, so a
// second Algorithm naming the slot can be checked against the first.
// Example: SlotRecord{base, bytes, alignment, lanes, ordering_id, ...}
struct SlotRecord {
  std::byte* base = nullptr;           // the block, in the arena
  std::size_t block_bytes = 0;         // its size, in bytes
  std::size_t alignment = 0;           // its alignment, in bytes
  std::size_t lane_count = 0;          // lanes per row
  const void* ordering_id = nullptr;   // SlotId of its ordering
  const void* indexing_id = nullptr;   // SlotId of its indexing
  const void* buffering_id = nullptr;  // SlotId of its buffer storage
};
// Every shared slot carved so far, keyed by its tag's SlotId.
using SlotMap = std::unordered_map<const void*, SlotRecord>;

// The parity a field's View reads: none for a single-buffered field.
//
// Buffering: the field's buffering.
// ParityTuple: SimContext's parity tuple.
// Returns: nullptr.
// Example: detail::ParityFor<SingleBuffering>(parities)
template <
    policy::buffering::BufferingPolicyLike Buffering,
    typename ParityTuple>
  requires(!policy::buffering::GroupBufferedLike<Buffering>)
const policy::buffering::BufferParity*
ParityFor(const ParityTuple& /*parities*/) {
  return nullptr;
}

// The parity a double-buffered field's View reads: its group's, carved before
// any View (context::ParityTupleFor).
//
// Buffering: the field's buffering.
// ParityTuple: SimContext's parity tuple.
// parities: the carved parities.
// Returns: the group's parity.
// Example: detail::ParityFor<Buffering>(parities)
template <policy::buffering::GroupBufferedLike Buffering, typename ParityTuple>
const policy::buffering::BufferParity* ParityFor(const ParityTuple& parities) {
  return std::get<context::BufferParitySlot<typename Buffering::BufferGroup>>(
             parities
  )
      .parity;
}

}  // namespace detail

}  // namespace achilles::engine::allocation
