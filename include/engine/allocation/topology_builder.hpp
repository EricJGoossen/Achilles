// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Plans every ordering and places its topology, and measures the arena.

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
#include "engine/allocation/field_builder.hpp"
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

// Every shared slot already counted, by SlotId: shared across every Algorithm
// measured, so a SharedAs tag two Algorithms name counts once, as Carve would
// carve it once.
using MeasureSlotSet = std::unordered_set<const void*>;

// Arena bytes Carve will take for field F: its region plus worst-case
// alignment slack, or nothing for a shared slot already counted.
//
// EnumT: the field enum.
// Traits: its field traits.
// F: the field.
// counted: (out) shared slots counted so far; F's is added.
// plans: every ordering's plan.
// Returns: the byte count.
// Example: MeasureField<E, T, E::kPose>(counted, plans)
template <typename EnumT, template <EnumT> class Traits, EnumT F>
std::size_t MeasureField(MeasureSlotSet& counted, const PlanMap& plans) {
  using V = FieldBuilder<EnumT, Traits, F>;
  std::size_t bytes =
      V::RegionBytes(V::RowCountFor(plans), V::SegmentsFor(plans));
  std::size_t alignment = V::Alignment();

  if constexpr (engine::FieldHasSlot<EnumT, Traits, F>) {
    using Tag = typename V::FieldTraits::SharedAs;
    if (!counted.insert(engine::SlotId<Tag>()).second) {
      return 0;
    }
  }
  // Arena::Allocate rounds its cursor up to `alignment` before bumping, so
  // a block carved right after a smaller-aligned one can waste up to
  // alignment-1 bytes this exact per-field sum wouldn't otherwise account
  // for. Padding every counted block by that worst case keeps this a safe
  // budget (Arena::Allocate asserts rather than grows on overflow) instead
  // of one that could under-allocate by a few bytes of alignment slop.
  return bytes + (alignment - 1);
}

// Arena bytes Carve will take for every field of one Algorithm.
//
// EnumT: the field enum.
// Traits: its field traits.
// Is: every field's index.
// counted: (out) shared slots counted so far.
// plans: every ordering's plan.
// Returns: the byte count.
// Example: MeasureAlgorithm<E, T>(counted, Indices{}, plans)
template <typename EnumT, template <EnumT> class Traits, std::size_t... Is>
std::size_t MeasureAlgorithm(
    MeasureSlotSet& counted, std::index_sequence<Is...>, const PlanMap& plans
) {
  return (
      MeasureField<EnumT, Traits, static_cast<EnumT>(Is)>(counted, plans) + ...
  );
}

// Plans one row order per ordering in List, keyed as FieldBuilder::RowsFor
// looks them up (SlotId<Policy>()).
// Example: auto plans = BuildPlanMap<Used>::Build(tree, lane_size);
template <typename List>
struct BuildPlanMap;

// The plans of one TypeList of orderings.
template <typename... Policies>
struct BuildPlanMap<util::TypeList<Policies...>> {
  static_assert(
      sizeof...(Policies) > 0,
      "SimAllocator: no ordering policy found across any hosted "
      "Algorithm's fields -- every FieldTraits must resolve to at least "
      "policy::ordering::LinearOrdering (the default)."
  );

  // Plans every ordering over `tree`.
  //
  // tree: the archetypes, in load order.
  // lane_size: the SIMD lane width rows are rounded to.
  // Returns: one plan per ordering.
  // Example: auto plans = BuildPlanMap<Used>::Build(tree, lane_size);
  static PlanMap Build(
      std::span<const domain::archetype::Archetype> tree, std::size_t lane_size
  ) {
    PlanMap plans;
    (plans.emplace(
         engine::SlotId<Policies>(), Policies::Build(tree, lane_size)
     ),
     ...);
    return plans;
  }
};

// Places one topology and layout per ordering in List in the arena, in the
// tuple shape SimContext stores (context::TopologyTupleFor). List is the one
// BuildPlanMap was built from.
// Example: auto topologies = BuildTopologyTuple<Used>::Build(plans, arena);
template <typename List>
struct BuildTopologyTuple;

// The topologies of one TypeList of orderings.
template <typename... Policies>
struct BuildTopologyTuple<util::TypeList<Policies...>> {
  // Copies every ordering's plan into the arena.
  //
  // plans: every ordering's plan.
  // arena: the arena.
  // Returns: one TopologySlot per ordering.
  // Example: auto topologies = BuildTopologyTuple<Used>::Build(plans, arena);
  static std::tuple<context::TopologySlot<Policies>...> Build(
      const PlanMap& plans, memory::Arena& arena
  ) {
    return std::tuple<context::TopologySlot<Policies>...>{MakeSlot<Policies>(
        PlanCopy::Into(arena, plans.at(engine::SlotId<Policies>()))
    )...};
  }

 private:
  // A JointTopology ordering's slot.
  //
  // Policy: the ordering.
  // allocated: its placed arrays.
  // Returns: the slot.
  // Example: MakeSlot<TopologicalOrdering>(placed)
  template <typename Policy>
    requires std::same_as<
        policy::ordering::TopologyOfT<Policy>,
        domain::topology::JointTopology>
  static context::TopologySlot<Policy> MakeSlot(PlanCopy::Allocated allocated) {
    return {allocated.topology, allocated.layout};
  }

  // A SegmentedTopology ordering's slot: the topology cut at instance offsets.
  //
  // Policy: the ordering.
  // allocated: its placed arrays.
  // Returns: the slot.
  // Example: MakeSlot<ListOrdering<Tag>>(placed)
  template <typename Policy>
    requires std::same_as<
        policy::ordering::TopologyOfT<Policy>,
        domain::topology::SegmentedTopology>
  static context::TopologySlot<Policy> MakeSlot(PlanCopy::Allocated allocated) {
    return {
        domain::topology::SegmentedTopology(
            allocated.topology, allocated.layout.InstanceOffsets()
        ),
        allocated.layout
    };
  }

  // A PairTopology ordering's slot: the topology plus each row's partner.
  //
  // Policy: the ordering.
  // allocated: its placed arrays.
  // Returns: the slot.
  // Example: MakeSlot<PairOrdering>(placed)
  template <typename Policy>
    requires std::same_as<
        policy::ordering::TopologyOfT<Policy>,
        domain::topology::PairTopology>
  static context::TopologySlot<Policy> MakeSlot(PlanCopy::Allocated allocated) {
    return {
        domain::topology::PairTopology(allocated.topology, allocated.partners),
        allocated.layout
    };
  }
};

}  // namespace detail

}  // namespace achilles::engine::allocation
