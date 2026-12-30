// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for domain/topology/topology_contract.hpp, checked
// against its concept and the real topologies. Compile-time only.
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "support/topology_archetype.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::domain::topology::SegmentedTopology;
using achilles::domain::topology::TopologyLike;
using achilles::test_support::TopologyArchetype;

static_assert(TopologyLike<TopologyArchetype>);
static_assert(TopologyLike<JointTopology>);
static_assert(TopologyLike<SegmentedTopology>);
static_assert(TopologyLike<PairTopology>);
static_assert(!TopologyLike<int>);
