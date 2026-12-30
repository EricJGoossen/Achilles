// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Copies an ordering's plan into the arena, as the topology and layout the sim
// keeps.

#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <span>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/ordering_plan.hpp"

namespace achilles::engine::allocation {

// Places an OrderingPlan's arrays in the arena: the JointTopology (each row's
// parent), the JointLayout (each row's joint) and, for a pair ordering, each
// row's partner.
// Example: auto placed = PlanCopy::Into(arena, plan);
struct PlanCopy {
  // The plan's arrays, viewed in the arena.
  // Example: PlanCopy::Allocated placed = PlanCopy::Into(arena, plan);
  struct Allocated {
    domain::topology::JointTopology topology;  // each row's parent
    domain::layout::JointLayout layout;        // each row's joint
    std::span<const std::size_t> partners;     // each row's partner, or empty
  };

  // Arena bytes Into needs, including worst-case alignment slack for each
  // array.
  //
  // plan: the plan to place.
  // Returns: the byte count.
  // Example: total += PlanCopy::Bytes(plan);
  static std::size_t Bytes(const domain::topology::OrderingPlan& plan) {
    return ArrayBytes(plan.parents) + ArrayBytes(plan.instance_offsets) +
           ArrayBytes(plan.sorted_rows) + ArrayBytes(plan.joints) +
           ArrayBytes(plan.partners);
  }

  // Copies every array of `plan` into `arena`.
  //
  // ArenaT: the arena's type.
  // arena: the arena, with at least Bytes(plan) free.
  // plan: the plan to place.
  // Returns: views of the copies.
  // Requires: arena has Bytes(plan) bytes free.
  // Example: auto placed = PlanCopy::Into(arena, plan);
  template <typename ArenaT>
  static Allocated Into(
      ArenaT& arena, const domain::topology::OrderingPlan& plan
  ) {
    return {
        domain::topology::JointTopology(
            CopyInto(arena, plan.parents), plan.lane_size
        ),
        domain::layout::JointLayout(
            CopyInto(arena, plan.instance_offsets),
            CopyInto(arena, plan.sorted_rows),
            CopyInto(arena, plan.joints)
        ),
        CopyInto(arena, plan.partners)
    };
  }

 private:
  // Arena bytes one array needs, with alignment slack: nothing for an empty
  // array, since CopyInto doesn't allocate one.
  //
  // T: the element type.
  // values: the array.
  // Returns: the byte count.
  // Example: ArrayBytes(plan.parents)
  template <typename T>
  static std::size_t ArrayBytes(const std::vector<T>& values) {
    return values.empty() ? 0 : (values.size() * sizeof(T)) + (alignof(T) - 1);
  }

  // Copies one array into the arena. An empty array (a list ordering with no
  // entries) takes no arena space.
  //
  // ArenaT: the arena's type.
  // T: the element type.
  // arena: the arena.
  // values: the array.
  // Returns: a view of the copy, or an empty span.
  // Example: CopyInto(arena, plan.parents)
  template <typename ArenaT, typename T>
  static std::span<const T> CopyInto(
      ArenaT& arena, const std::vector<T>& values
  ) {
    if (values.empty()) {
      return {};
    }
    auto* storage =
        std::bit_cast<T*>(arena.Allocate(values.size() * sizeof(T), alignof(T))
        );
    std::ranges::copy(values, storage);
    return {storage, values.size()};
  }
};

}  // namespace achilles::engine::allocation
