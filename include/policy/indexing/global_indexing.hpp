// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One element for the whole sim.

#pragma once

#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>

#include "domain/layout/joint_layout.hpp"
#include "policy/indexing/base_indexing.hpp"

namespace achilles::policy::indexing {

// One element for the whole field: a quantity the whole sim shares, such as a
// dot product summed over every row. A scalar load reads it plainly at index
// 0, what a GlobalTraversal's Op updates; a batched load resolves to
// BroadcastIndex{0}, so every lane reads it and each call's lanes sum into it
// -- how a tree, linear or pair pass reduces into it. Never padding.
// Example: using Indexing = GlobalIndexing;
struct GlobalIndexing : BaseIndexing {
  // One element, whatever the row count.
  static constexpr std::size_t Count(std::size_t /*rows*/) { return 1; }

  // A scalar load: the one element, plainly.
  //
  // Slot: the argument's position in the indices.
  // LoadLanes: 1.
  // Returns: 0.
  // Example: GlobalIndexing::Resolve<0, 1>(indices, rows);
  template <std::size_t Slot, std::size_t LoadLanes>
    requires(LoadLanes == 1)
  static constexpr std::size_t
  Resolve(const auto& /*indices*/, std::size_t /*rows*/) {
    return 0;
  }

  // A batched load: the one element, broadcast in and summed out.
  //
  // Slot: the argument's position in the indices.
  // LoadLanes: the batch width, above 1.
  // Returns: BroadcastIndex{0}.
  // Example: GlobalIndexing::Resolve<0, 8>(indices, rows);
  template <std::size_t Slot, std::size_t LoadLanes>
    requires(LoadLanes > 1)
  static constexpr BroadcastIndex
  Resolve(const auto& /*indices*/, std::size_t /*rows*/) {
    return BroadcastIndex{0};
  }
};

static_assert(IndexingPolicyLike<GlobalIndexing>);

}  // namespace achilles::policy::indexing
