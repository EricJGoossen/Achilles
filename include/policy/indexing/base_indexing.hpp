// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every indexing policy derives from, its concept, and the
// broadcast index.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>

#include "domain/layout/joint_layout.hpp"

namespace achilles::policy::indexing {

// What every indexing policy derives from: the logic they share. Never used
// polymorphically.
// Example: struct RowIndexing : BaseIndexing { ... };
struct BaseIndexing {
  // Seeds nothing: only a row-indexed field has padding rows of its own.
  //
  // WriteElement: callable as write(element).
  // Example: Indexing::SeedPadding(write, layout, rows);
  template <typename WriteElement>
  static void SeedPadding(
      const WriteElement& /*write*/,
      const domain::layout::JointLayout& /*layout*/,
      std::size_t /*rows*/
  ) {}
};

// A traversal's source index naming one raw row, splatted across every lane,
// rather than a lane group gathered lane for lane: what a PairTraversal hands
// every row-indexed field it pairs against a whole group. A type, not a flag,
// so which load an argument gets is settled at compile time. Read, it
// broadcasts; written, it's a reduction: the Op's output starts zeroed and is
// stored as row += the sum of its lanes (FieldCursor's accumulating Store).
// `lanes` limits that sum: a tree pass whose lane group shares one parent row
// sums only its real rows into it, never its padding.
// Example: invoker(target_group, BroadcastIndex{source_row});
struct BroadcastIndex {
  std::size_t row;                          // the one raw row
  std::uint64_t lanes = ~std::uint64_t{0};  // bit i: lane i is summed
};

// Guarantees P is an index space: an empty type whose Count(rows) says how
// many elements a field holds per View row count. An index space also
// resolves a traversal's (target, source, ...) tuple to the one element an
// argument reads -- Resolve<Slot, Lanes>(indices, rows) -- and names which
// elements are padding (SeedPadding); those are checked where used. A new
// index space is a new policy, not a branch in View or SimAllocator.
template <typename P>
concept IndexingPolicyLike = std::is_empty_v<P> && requires(std::size_t rows) {
  { P::Count(rows) } -> std::same_as<std::size_t>;
};

}  // namespace achilles::policy::indexing
