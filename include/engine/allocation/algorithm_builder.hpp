// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Builds one algorithm's fields and view.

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

namespace detail {

// Builds one Algorithm's View, recovering EnumT and Traits from
// Algorithm<EnumT, Traits> by partial specialization.
// Example: auto view = AlgorithmBuilder<ABAAlgorithm>::Carve(arena, ...);
template <typename AlgorithmT>
struct AlgorithmBuilder;

// The builder of one Algorithm<EnumT, Traits>.
template <typename EnumT, template <EnumT> class Traits>
struct AlgorithmBuilder<engine::Algorithm<EnumT, Traits>> {
  using View = typename engine::Algorithm<EnumT, Traits>::View;

  // The most lanes any field's layout needs.
  //
  // Is: every field's index.
  // Returns: the lane count, at least 1.
  // Example: MaxLaneCount(std::make_index_sequence<N>{})
  template <std::size_t... Is>
  static constexpr std::size_t MaxLaneCount(std::index_sequence<Is...>) {
    std::size_t result = 1;
    ((result = std::max(
          result,
          FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::LaneCount()
      )),
     ...);
    return result;
  }

  // The largest alignment any field's layout needs.
  //
  // Is: every field's index.
  // Returns: the alignment, in bytes, at least 1.
  // Example: MaxAlignment(std::make_index_sequence<N>{})
  template <std::size_t... Is>
  static constexpr std::size_t MaxAlignment(std::index_sequence<Is...>) {
    std::size_t result = 1;
    ((result = std::max(
          result,
          FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::Alignment()
      )),
     ...);
    return result;
  }

  // The most lanes any of this Algorithm's fields needs.
  //
  // Returns: the lane count.
  // Example: AlgorithmBuilder<A>::RequiredLaneSize()
  static constexpr std::size_t RequiredLaneSize() {
    return MaxLaneCount(
        std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{}
    );
  }
  // The largest alignment any of this Algorithm's fields needs.
  //
  // Returns: the alignment, in bytes.
  // Example: AlgorithmBuilder<A>::RequiredAlignment()
  static constexpr std::size_t RequiredAlignment() {
    return MaxAlignment(
        std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{}
    );
  }

  // Arena bytes Carve will take for this Algorithm's fields.
  //
  // counted: (out) shared slots counted so far.
  // plans: every ordering's plan.
  // Returns: the byte count.
  // Example: AlgorithmBuilder<A>::MeasureExact(counted, plans)
  static std::size_t MeasureExact(
      MeasureSlotSet& counted, const PlanMap& plans
  ) {
    return MeasureAlgorithm<EnumT, Traits>(
        counted,
        std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{},
        plans
    );
  }

  // The View's row count per ordering its fields use (View::Orderings).
  //
  // Orderings: the View's orderings.
  // plans: every ordering's plan.
  // Returns: one count per ordering.
  // Example: RowCountsOf(typename View::Orderings{}, plans)
  template <typename... Orderings>
  static typename View::RowCounts RowCountsOf(
      util::TypeList<Orderings...> /*orderings*/, const PlanMap& plans
  ) {
    return {plans.at(engine::SlotId<Orderings>()).ViewInstanceCount()...};
  }

  // Carves every field's block, then seeds, fills and replicates them, and
  // wraps them in a View.
  //
  // ParityTuple: SimContext's parity tuple.
  // Is: every field's index.
  // arena: the arena.
  // slots: (out) every shared slot carved.
  // plans: every ordering's plan.
  // archetypes: the loaded archetypes.
  // parities: every buffer group's parity.
  // Returns: the View.
  // Example: CarveView(std::make_index_sequence<N>{}, arena, slots, ...)
  template <typename ParityTuple, std::size_t... Is>
  static View CarveView(
      std::index_sequence<Is...>,
      memory::Arena& arena,
      SlotMap& slots,
      const PlanMap& plans,
      const domain::archetype::ArchetypeSet& archetypes,
      const ParityTuple& parities
  ) {
    const std::array<std::size_t, sizeof...(Is)> row_counts{
        FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::RowCountFor(plans
        )...
    };
    const std::array<std::vector<std::size_t>, sizeof...(Is)> segments{
        FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::SegmentsFor(plans
        )...
    };
    std::array<std::byte*, sizeof...(Is)> type_bases{
        FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::Carve(
            arena, slots, row_counts[Is], segments[Is]
        )...
    };
    // Each field's RowTable: a segmented field's slot is initialized from
    // its table; an empty one has nothing to initialize.
    typename View::RowTables row_tables{
        FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::template RowSlot<
            Is>(segments[Is])...
    };
    // Seed after every block exists. Seeding a shared field again from a
    // second Algorithm rewrites the same values, so it's harmless.
    (FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::SeedPadding(
         type_bases[Is],
         row_counts[Is],
         FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::RowsFor(plans)
     ),
     ...);
    // Populate after seeding, so archetype data wins over a padding seed.
    (FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::Populate(
         type_bases[Is],
         row_counts[Is],
         FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::RowsFor(plans),
         archetypes
     ),
     ...);
    // Last, once the first block holds its final initial contents.
    (FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::Replicate(
         type_bases[Is], row_counts[Is], segments[Is]
     ),
     ...);
    std::array<const policy::buffering::BufferParity*, sizeof...(Is)>
        field_parities{ParityFor<
            typename FieldBuilder<EnumT, Traits, static_cast<EnumT>(Is)>::
                FieldBuffering>(parities)...};
    return View(
        type_bases,
        RowCountsOf(typename View::Orderings{}, plans),
        field_parities,
        row_tables
    );
  }

  // Builds this Algorithm's View in the arena.
  //
  // ParityTuple: SimContext's parity tuple.
  // arena: the arena.
  // slots: (out) every shared slot carved; the first Algorithm naming a tag
  // carves it.
  // plans: every ordering's plan.
  // archetypes: the loaded archetypes.
  // parities: every buffer group's parity.
  // Returns: the View.
  // Example: AlgorithmBuilder<A>::Carve(arena, slots, plans, set, parities)
  template <typename ParityTuple>
  static View Carve(
      memory::Arena& arena,
      SlotMap& slots,
      const PlanMap& plans,
      const domain::archetype::ArchetypeSet& archetypes,
      const ParityTuple& parities
  ) {
    return CarveView(
        std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{},
        arena,
        slots,
        plans,
        archetypes,
        parities
    );
  }
};

}  // namespace detail

}  // namespace achilles::engine::allocation
