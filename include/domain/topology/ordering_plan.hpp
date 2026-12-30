// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An ordering's row placement as plain arrays: what an ordering policy's Build
// produces, before the sim copies it into the arena.

#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"

namespace achilles::domain::topology {

// What an ordering policy's Build produces: its row placement, as plain
// arrays, and the lane width it padded to. Scratch, living only while
// SimAllocator builds the sim, which copies it into the arena
// (engine::allocation::PlanCopy). Topology() and Layout() view its own arrays,
// for use before allocating.
// Example: OrderingPlan plan = TopologicalOrdering::Build(archetypes, 8);
struct OrderingPlan {
  // A tree or list ordering's plan.
  //
  // parents: per padded row, its parent's row, or the base row (parents.size())
  //   for a root joint and for padding; for a list ordering, link rows into
  //   another ordering.
  // instance_offsets: see domain::layout::JointLayout's constructor.
  // sorted_rows: see domain::layout::JointLayout's constructor.
  // joints: see domain::layout::JointLayout's constructor.
  // lane_size: the lane width every block is padded to.
  // Example: return OrderingPlan(parents, offsets, rows, joints, lane_size);
  OrderingPlan(
      std::vector<std::size_t> parents,
      std::vector<std::size_t> instance_offsets,
      std::vector<std::size_t> sorted_rows,
      std::vector<domain::layout::JointRef> joints,
      std::size_t lane_size
  )
      : parents(std::move(parents)),
        instance_offsets(std::move(instance_offsets)),
        sorted_rows(std::move(sorted_rows)),
        joints(std::move(joints)),
        lane_size(lane_size) {}

  // A pair ordering's plan (PairOrdering): `parents` holds each row's source,
  // and `partners` each row's partner (domain::topology::PairTopology).
  //
  // parents: per padded row, its source.
  // partners: per padded row, its partner, or PairTopology::kNoPartner.
  // instance_offsets: see domain::layout::JointLayout's constructor.
  // sorted_rows: see domain::layout::JointLayout's constructor.
  // joints: see domain::layout::JointLayout's constructor.
  // lane_size: the lane width every block is padded to.
  // Example: return OrderingPlan(sources, partners, offsets, rows, joints, n);
  OrderingPlan(
      std::vector<std::size_t> parents,
      std::vector<std::size_t> partners,
      std::vector<std::size_t> instance_offsets,
      std::vector<std::size_t> sorted_rows,
      std::vector<domain::layout::JointRef> joints,
      std::size_t lane_size
  )
      : parents(std::move(parents)),
        instance_offsets(std::move(instance_offsets)),
        sorted_rows(std::move(sorted_rows)),
        joints(std::move(joints)),
        partners(std::move(partners)),
        lane_size(lane_size) {}

  // The topology over this plan's own `parents`.
  JointTopology Topology() const { return {parents, lane_size}; }
  // The layout over this plan's own arrays.
  domain::layout::JointLayout Layout() const {
    return {instance_offsets, sorted_rows, joints};
  }

  // How many rows every field block holds: every padded row plus the base row,
  // rounded up to the lane width again, so a batched load spanning the tail
  // never loses a partial batch (PlanarLayout::IsLaneMultiple).
  //
  // Returns: the row count.
  // Example: std::size_t rows = plan.ViewInstanceCount();
  std::size_t ViewInstanceCount() const {
    std::size_t needed = parents.size() + 1;
    return (needed + lane_size - 1) / lane_size * lane_size;
  }

  std::vector<std::size_t> parents;              // per padded row, its source
  std::vector<std::size_t> instance_offsets;     // per instance, then end
  std::vector<std::size_t> sorted_rows;          // per real joint
  std::vector<domain::layout::JointRef> joints;  // per padded row
  std::vector<std::size_t> partners;             // a pair plan's partners
  std::size_t lane_size;                         // the padding width
};

}  // namespace achilles::domain::topology
