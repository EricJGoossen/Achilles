// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Builds the arena and the SimContext from the archetypes at init.
// Doc: docs/code/engine_allocation_sim_allocator.md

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
#include "engine/allocation/algorithm_builder.hpp"
#include "engine/allocation/plan_copy.hpp"
#include "engine/allocation/topology_builder.hpp"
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

// Owns one sim's arena and builds everything in it: one topology and layout
// per ordering any hosted field names, one parity per buffer group, one View
// per hosted Algorithm. Archetypes are given once; to resize, build a new
// SimAllocator.
// Example: auto state = SimAllocator<ABAAlgorithm, EulerAlgorithm>::Build(set);
template <engine::AlgorithmLike... Algorithms>
class SimAllocator {
  // SimContext's own list, so the plans and SimContext's topology tuple agree.
  using UsedOrderings = context::UsedOrderingsFor<Algorithms...>;

 public:
  // The built sim: the arena and the context viewing it, moved out together.
  // Example: auto [arena, context] = SimAllocator<A>::Build(set);
  struct State {
    engine::memory::Arena arena;                 // owns every block
    context::SimContext<Algorithms...> context;  // views the arena
  };

  // Builds every topology, layout, parity and View from `archetypes`, which
  // need not outlive the call.
  //
  // archetypes: the loaded archetypes.
  // Example: SimAllocator<A> allocator(archetypes);
  explicit SimAllocator(const domain::archetype::ArchetypeSet& archetypes)
      : plans_(BuildPlans(archetypes)),
        state_({{MeasureBytes(), RequiredAlignment()}, BuildContext(archetypes)}
        ) {}

  // Builds and extracts in one call.
  //
  // archetypes: the loaded archetypes.
  // Returns: the built sim.
  // Example: auto state = SimAllocator<A>::Build(archetypes);
  static State Build(const domain::archetype::ArchetypeSet& archetypes) {
    return SimAllocator(archetypes).Extract();
  }

  // A fresh copy of the context; it borrows only the arena.
  //
  // Returns: the context.
  // Example: auto context = allocator.SimContext();
  context::SimContext<Algorithms...> SimContext() const {
    return state_.context;
  }

  // Moves the built sim out; rvalue-only, so a SimAllocator still in use can't
  // be emptied.
  //
  // Returns: the built sim.
  // Example: auto state = std::move(allocator).Extract();
  State Extract() && { return std::move(state_); }

  // Forwards to SimContext::LayoutFor.
  template <policy::ordering::OrderingPolicyLike PolicyT>
  domain::layout::JointLayout LayoutFor() const {
    return state_.context.template LayoutFor<PolicyT>();
  }

  // Forwards to SimContext::TopologyFor.
  template <policy::ordering::OrderingPolicyLike PolicyT>
  policy::ordering::TopologyOfT<PolicyT> TopologyFor() const {
    return state_.context.template TopologyFor<PolicyT>();
  }

  // Forwards to SimContext::ViewFor.
  template <engine::AlgorithmLike AlgorithmT>
  typename AlgorithmT::View ViewFor() const {
    return state_.context.template ViewFor<AlgorithmT>();
  }

  // The most lanes any hosted Algorithm needs.
  //
  // Returns: the lane count, at least 1.
  // Example: SimAllocator<A, B>::RequiredLaneSize()
  static constexpr std::size_t RequiredLaneSize() {
    return std::max(
        {std::size_t{1},
         detail::AlgorithmBuilder<Algorithms>::RequiredLaneSize()...}
    );
  }

  // The largest alignment any hosted Algorithm needs.
  //
  // Returns: the alignment, in bytes, at least 1.
  // Example: SimAllocator<A, B>::RequiredAlignment()
  static constexpr std::size_t RequiredAlignment() {
    return std::max(
        {std::size_t{1},
         detail::AlgorithmBuilder<Algorithms>::RequiredAlignment()...}
    );
  }

 private:
  // Plans one row order per ordering any hosted field names.
  //
  // archetypes: the loaded archetypes.
  // Returns: the plans.
  // Example: plans_(BuildPlans(archetypes))
  static detail::PlanMap BuildPlans(
      const domain::archetype::ArchetypeSet& archetypes
  ) {
    return detail::BuildPlanMap<UsedOrderings>::Build(
        archetypes.All(), RequiredLaneSize()
    );
  }

  // The arena's exact size: every field, shared slots once, plus every plan's
  // arrays and every parity, each with alignment slack.
  //
  // Returns: the byte count.
  // Example: memory::Arena arena(MeasureBytes(), RequiredAlignment());
  std::size_t MeasureBytes() const {
    detail::MeasureSlotSet counted;
    std::size_t total =
        (detail::AlgorithmBuilder<Algorithms>::MeasureExact(counted, plans_) +
         ...);
    for (const auto& [id, plan] : plans_) {
      total += PlanCopy::Bytes(plan);
    }
    total += std::tuple_size_v<context::ParityTupleFor<Algorithms...>> *
             (sizeof(policy::buffering::BufferParity) +
              (alignof(policy::buffering::BufferParity) - 1));
    return total;
  }

  // Carves everything SimContext holds out of state_.arena, already built by
  // then: the topologies, one parity per buffer group, then every View with its
  // fields' parities.
  //
  // archetypes: the loaded archetypes.
  // Returns: the context.
  // Example: state_({arena, BuildContext(archetypes)})
  context::SimContext<Algorithms...> BuildContext(
      const domain::archetype::ArchetypeSet& archetypes
  ) {
    auto topologies = BuildTopologies();
    auto parities = std::apply(
        [this](auto... slots) {
          return context::ParityTupleFor<Algorithms...>{CarveParity(slots)...};
        },
        context::ParityTupleFor<Algorithms...>{}
    );
    auto views = BuildViews(
        archetypes, parities, std::make_index_sequence<sizeof...(Algorithms)>{}
    );
    return context::SimContext<Algorithms...>(
        std::move(topologies), std::move(views), parities
    );
  }

  // Carves one group's parity, value-initialized so the group starts reading
  // half 0.
  //
  // Group: the buffer group.
  // Returns: its slot.
  // Example: CarveParity(BufferParitySlot<Group>{})
  template <typename Group>
  context::BufferParitySlot<Group> CarveParity(
      context::BufferParitySlot<Group> /*group*/
  ) {
    std::byte* bytes = state_.arena.Allocate(
        sizeof(policy::buffering::BufferParity),
        alignof(policy::buffering::BufferParity)
    );
    return {std::construct_at(
        std::bit_cast<policy::buffering::BufferParity*>(bytes)
    )};
  }

  // Places every ordering's topology and layout in the arena, in SimContext's
  // tuple shape.
  //
  // Returns: the topologies.
  // Example: auto topologies = BuildTopologies();
  context::TopologyTupleFor<Algorithms...> BuildTopologies() {
    return detail::BuildTopologyTuple<UsedOrderings>::Build(
        plans_, state_.arena
    );
  }

  // Builds every hosted Algorithm's View, left to right: the first Algorithm
  // naming a SharedAs tag carves its slot.
  //
  // archetypes: the loaded archetypes.
  // parities: every buffer group's parity.
  // Returns: one View per Algorithm.
  // Example: BuildViews(archetypes, parities, std::make_index_sequence<N>{})
  template <std::size_t... Is>
  std::tuple<typename Algorithms::View...> BuildViews(
      const domain::archetype::ArchetypeSet& archetypes,
      const context::ParityTupleFor<Algorithms...>& parities,
      std::index_sequence<Is...> /*algorithms*/
  ) {
    detail::SlotMap slots;
    return std::tuple<typename Algorithms::View...>(
        detail::AlgorithmBuilder<Algorithms>::Carve(
            state_.arena, slots, plans_, archetypes, parities
        )...
    );
  }

  detail::PlanMap plans_;  // scratch: every ordering's plan
  State state_;            // the arena and context being built
};

// SimAllocator<Algorithms...> from a util::TypeList<Algorithms...>, so the
// hosted list is named once (algorithms/registry.hpp) and reused for the sim's
// type.
// Example: using Allocator = SimAllocatorForT<RegisteredAlgorithms>;
template <typename List>
struct SimAllocatorFor;

// The SimAllocator of one TypeList.
template <engine::AlgorithmLike... Algorithms>
struct SimAllocatorFor<util::TypeList<Algorithms...>> {
  using Type = SimAllocator<Algorithms...>;
};

// The SimAllocator of a TypeList of Algorithms (SimAllocatorFor).
template <typename List>
using SimAllocatorForT = typename SimAllocatorFor<List>::Type;

}  // namespace achilles::engine::allocation
