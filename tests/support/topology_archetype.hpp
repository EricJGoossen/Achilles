// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for domain::topology::TopologyLike, shared by the
// tests of its generic consumers (the traversals and the op invoker).

#pragma once

#include <cstddef>
#include <vector>

#include "domain/topology/topology_contract.hpp"

namespace achilles::test_support {

// Exactly what TopologyLike requires: a row count and each row's source,
// here `parents`. Used instead of a real JointTopology so a test describes
// only how generic code walks a topology, free of JointTopology's own
// batch-safety rules (domain_topology_joint_topology.cpp).
// Example: TopologyArchetype topology{{3, 0, 1}};
struct TopologyArchetype {
  std::vector<std::size_t> parents;  // per row, its source

  std::size_t Size() const { return parents.size(); }
  std::size_t operator[](std::size_t i) const { return parents[i]; }
};
static_assert(domain::topology::TopologyLike<TopologyArchetype>);

}  // namespace achilles::test_support
