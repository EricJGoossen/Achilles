// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Rows in dependency order, each level padded so no parent shares a lane
// group with its child.

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/joint_topology.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::ordering {

// The tree ordering: dependency-level order (breadth-first from the roots),
// each level padded to a lane multiple so no parent and child share a lane
// group, plus the reserved base row. What every per-joint pass over a tree
// uses.
// Example: using Ordering = TopologicalOrdering;
struct TopologicalOrdering : public BaseOrdering {
 public:
  // Plans every archetype's joints in dependency order, archetype blocks by
  // depth.
  //
  // tree: every archetype.
  // lane_size: the lane width.
  // Returns: the plan.
  // Requires: no archetype depends on itself.
  // Example: OrderingPlan plan = TopologicalOrdering::Build(archetypes, 8);
  static domain::topology::OrderingPlan Build(
      std::span<const Archetype> tree, std::size_t lane_size
  );

 private:
  // One tree's children, CSR-style: node p's children are
  // children[offsets[p]] .. children[offsets[p + 1] - 1].
  struct ChildrenCsr {
    std::vector<std::size_t> offsets;   // n + 1 prefix sums
    std::vector<std::size_t> children;  // every non-root node, by parent
  };

  // CSR-style children lists for a tree given as one parent-per-node array:
  // two passes over one count array rather than `n` individually-allocated
  // per-node vectors. Kept out of SortTree so its own cognitive complexity
  // stays under the project's threshold.
  // Requires: every parent in tree_structure is a node of it, or kNoParent.
  static ChildrenCsr BuildChildrenCsr(
      std::span<const std::size_t> tree_structure
  );

  // One archetype's tree in dependency order: each local joint's sorted local
  // position. Runs once per archetype, since every instance shares it.
  //
  // tree_structure: each joint's parent, one kNoParent root.
  // Returns: local joint -> sorted position, dense over [0, n).
  // Example: auto order = SortTree(archetype.tree_structure);
  static std::vector<std::size_t> SortTree(
      std::span<const std::size_t> tree_structure
  );

  // Each archetype's dependency depth: the root archetype 0, every other one
  // more than the deepest archetype any of its instances attaches into. An
  // archetype that depends on itself has no depth, reported as kNoParent, which
  // Build asserts against.
  //
  // tree: every archetype.
  // Returns: each archetype's depth, or kNoParent.
  // Example: auto depths = ArchetypeDepths(tree);
  static std::vector<std::size_t> ArchetypeDepths(
      std::span<const Archetype> tree
  );
};

static_assert(OrderingPolicyLike<TopologicalOrdering>);

}  // namespace achilles::policy::ordering
