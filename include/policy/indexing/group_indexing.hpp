// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One element per lane group of rows.

#pragma once

#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>

#include "domain/layout/joint_layout.hpp"
#include "policy/indexing/base_indexing.hpp"

namespace achilles::policy::indexing {

// One element per lane group of rows: a fact about a whole group at once,
// such as a Lanes-bit ActivationMask with bit t for row t (a compare's
// movemask, a warp ballot) -- which of a pair group overlap, say. Read and
// written as the field's plain scalar at the target group. Nothing to seed.
// Example: using Indexing = GroupIndexing<kLanes>;
template <std::size_t Lanes>
  requires(Lanes > 0)
struct GroupIndexing : BaseIndexing {
  // One element per lane group.
  static constexpr std::size_t Count(std::size_t rows) { return rows / Lanes; }

  // The group the argument's slot names, plainly.
  //
  // Slot: the argument's position in the indices.
  // LoadLanes: 1.
  // indices: the traversal's tuple, target group first.
  // Returns: the group.
  // Example: GroupIndexing<8>::Resolve<0, 1>(indices, rows);
  template <std::size_t Slot, std::size_t LoadLanes>
    requires(LoadLanes == 1)
  static constexpr std::size_t
  Resolve(const auto& indices, std::size_t /*rows*/) {
    return std::get<Slot>(indices);
  }
};

static_assert(IndexingPolicyLike<GroupIndexing<4>>);

}  // namespace achilles::policy::indexing
