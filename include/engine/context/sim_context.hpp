// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Holds every view and topology, and runs step lists.
// Doc: docs/code/engine_context_sim_context.md

#pragma once

#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>

#include "domain/layout/joint_layout.hpp"
#include "domain/topology/joint_topology.hpp"
#include "engine/algorithm.hpp"
#include "engine/binding.hpp"
#include "engine/spec/step_contract.hpp"
#include "engine/spec/view_contract.hpp"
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

namespace achilles::engine::context {

namespace detail {

// Declared, never defined: names the TypeList of every field's ordering in one
// Algorithm, inside decltype. UsedOrderingsFor de-dups these across a pack.
//
// EnumT: the field enum.
// Traits: its field traits.
// Is: every field's index.
// Returns: the list type.
// Example: decltype(CollectFieldOrderings<E, T>(std::make_index_sequence<N>{}))
template <typename EnumT, template <EnumT> class Traits, std::size_t... Is>
auto CollectFieldOrderings(std::index_sequence<Is...>)
    -> util::TypeList<
        engine::FieldOrderingT<EnumT, Traits, static_cast<EnumT>(Is)>...>;

// An Algorithm's fields' orderings (the specialization below).
template <typename AlgorithmT>
struct AlgorithmOrderings;

// A field's buffer group as a TypeList: nothing for a single-buffered field.
// Example: typename BufferGroupsOf<SingleBuffering>::Type  // TypeList<>
template <typename Buffering>
struct BufferGroupsOf {
  using Type = util::TypeList<>;
};

// A double-buffered field's group.
template <policy::buffering::GroupBufferedLike Buffering>
struct BufferGroupsOf<Buffering> {
  using Type = util::TypeList<typename Buffering::BufferGroup>;
};

// Declared, never defined: names the TypeList of every field's buffer group
// in one Algorithm.
//
// EnumT: the field enum.
// Traits: its field traits.
// Is: every field's index.
// Returns: the list type.
// Example: decltype(CollectFieldBufferGroups<E, T>(Indices{}))
template <typename EnumT, template <EnumT> class Traits, std::size_t... Is>
auto CollectFieldBufferGroups(std::index_sequence<Is...>)
    -> util::ConcatT<typename BufferGroupsOf<
        engine::FieldBufferingT<EnumT, Traits, static_cast<EnumT>(Is)>>::
                         Type...>;

// An Algorithm's fields' buffer groups (the specialization below).
template <typename AlgorithmT>
struct AlgorithmBufferGroups;

// Every buffer group one Algorithm's fields name.
template <typename EnumT, template <EnumT> class Traits>
struct AlgorithmBufferGroups<engine::Algorithm<EnumT, Traits>> {
  using Type = decltype(CollectFieldBufferGroups<EnumT, Traits>(
      std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{}
  ));
};

// Every ordering one Algorithm's fields name.
template <typename EnumT, template <EnumT> class Traits>
struct AlgorithmOrderings<engine::Algorithm<EnumT, Traits>> {
  using Type = decltype(CollectFieldOrderings<EnumT, Traits>(
      std::make_index_sequence<static_cast<std::size_t>(EnumT::kCount)>{}
  ));
};

}  // namespace detail

// Every distinct ordering any field of Algorithms... names, de-duplicated:
// fields sharing a policy (ABA and Euler both name TopologicalOrdering) share
// one topology. Public, since SimContext and SimAllocator must name the same
// list.
template <engine::AlgorithmLike... Algorithms>
using UsedOrderingsFor = util::UniqueT<
    util::ConcatT<typename detail::AlgorithmOrderings<Algorithms>::Type...>>;

// Every distinct buffer group any double-buffered field of Algorithms...
// names: one parity each, however many fields share it.
template <engine::AlgorithmLike... Algorithms>
using UsedBufferGroupsFor = util::UniqueT<
    util::ConcatT<typename detail::AlgorithmBufferGroups<Algorithms>::Type...>>;

// Group's parity: carved once in the arena by SimAllocator, so every View,
// BufferedScalar and copy of the SimContext points at the same value.
// Example: std::get<BufferParitySlot<Group>>(parities_).parity->value ^= 1U;
template <typename Group>
struct BufferParitySlot {
  policy::buffering::BufferParity* parity;  // in the arena
};

// One ordering's topology and layout, wrapped so each entry of SimContext's
// tuple is its own type for std::get, though topologies share a type. Both
// view the arena, so the slot is trivially copyable.
// Example: std::get<TopologySlot<TopologicalOrdering>>(topologies_).topology
template <typename Policy>
struct TopologySlot {
  policy::ordering::TopologyOfT<Policy> topology;  // each row's source
  domain::layout::JointLayout layout;              // each row's joint
};

// The tuple SimContext stores its parities in: one BufferParitySlot per used
// buffer group.
template <engine::AlgorithmLike... Algorithms>
using ParityTupleFor = util::ToTupleT<
    util::TransformT<BufferParitySlot, UsedBufferGroupsFor<Algorithms...>>>;

// The tuple SimContext stores its topologies in: one TopologySlot per used
// ordering, in UsedOrderingsFor order.
template <engine::AlgorithmLike... Algorithms>
using TopologyTupleFor = util::ToTupleT<
    util::TransformT<TopologySlot, UsedOrderingsFor<Algorithms...>>>;

// What a Step works on: every hosted Algorithm's View, one topology and layout
// per ordering, and every buffer group's parity. Holds its own cheap copies,
// so it outlives the SimAllocator that built it; only the arena must stay
// alive. Everything is looked up by type at compile time: naming one the sim
// doesn't carry fails to compile.
// Example: auto view = sim_state.ViewFor<ABAView>();
template <engine::AlgorithmLike... Algorithms>
class SimContext {
 public:
  // A context over what SimAllocator built.
  //
  // topologies: one per used ordering.
  // views: one per hosted Algorithm.
  // parities: one per used buffer group.
  // Example: SimContext<Algorithms...> context(topologies, views, parities);
  SimContext(
      TopologyTupleFor<Algorithms...> topologies,
      std::tuple<typename Algorithms::View...> views,
      ParityTupleFor<Algorithms...> parities = {}
  )
      : topologies_(std::move(topologies)),
        views_(std::move(views)),
        parities_(std::move(parities)) {}

  // An ordering's topology, by the ordering's type, as a Step names it.
  //
  // Policy: the ordering.
  // Returns: its topology.
  // Example: const auto& rows = sim_state.TopologyFor<TopologicalOrdering>();
  template <policy::layout::LayoutPolicyLike Policy>
  const policy::ordering::TopologyOfT<Policy>& TopologyFor() const {
    return std::get<TopologySlot<Policy>>(topologies_).topology;
  }

  // Where an ordering placed each joint.
  //
  // Policy: the ordering.
  // Returns: its layout.
  // Example: auto row = sim.LayoutFor<TopologicalOrdering>().ToSorted(i, j);
  template <policy::layout::LayoutPolicyLike Policy>
  const domain::layout::JointLayout& LayoutFor() const {
    return std::get<TopologySlot<Policy>>(topologies_).layout;
  }

  // An Algorithm's View, by the Algorithm: for a caller holding the Algorithm
  // rather than its View type.
  //
  // A: the hosted Algorithm.
  // Returns: its View.
  // Example: auto view = sim.ViewFor<ABAAlgorithm>();
  template <engine::AlgorithmLike A>
  typename A::View ViewFor() const {
    return ViewFor<typename A::View>();
  }

  // A View, by its own type, as a Step names it. Constrained away from
  // AlgorithmLike so the two overloads never collide.
  //
  // ViewT: a hosted View type.
  // Returns: the View.
  // Example: auto view = sim_state.ViewFor<ABAView>();
  template <typename ViewT>
    requires(!engine::AlgorithmLike<ViewT>)
  ViewT ViewFor() const {
    return std::get<ViewT>(views_);
  }

  // Swaps Group's halves: every field in Group reads the half it was writing.
  // One flip covers every View over the group, copies included. A Step flips
  // its own groups before its passes.
  //
  // Group: a used buffer group.
  // Example: sim_state.FlipParity<JointTorqueSlot>();
  template <typename Group>
  void FlipParity() const {
    std::get<BufferParitySlot<Group>>(parities_).parity->value ^= 1U;
  }

  // Runs every Step in StepList once, left to right, each with this context,
  // `config` and `dt`. The list is the caller's: hosting an Algorithm and
  // stepping it are separate decisions, and one tick can step a Step several
  // times (algorithms/step_lists.hpp).
  //
  // StepList: a util::TypeList of StepLike types.
  // Config: the whole-sim config type (interface::SimConfig).
  // DtT: the timestep's type.
  // dt: the tick's length, in s.
  // config: the sim's config.
  // Example: context.Step<algorithms::SemiImplicitEuler>(dt, config);
  template <typename StepList, typename Config, std::floating_point DtT>
  void Step(DtT dt, const Config& config) const {
    [&]<spec::StepLike... Steps>(util::TypeList<Steps...> /*step_list*/) {
      static_assert(
          (util::kIsOneOfV<
               typename Steps::FieldEnum,
               typename Algorithms::Enum...> &&
           ...),
          "SimContext::Step<StepList>: every Step in StepList must run over "
          "an Algorithm this SimContext hosts"
      );
      (Steps::Step(*this, config, dt), ...);
    }(StepList{});
  }

  // Runs StepList while A's field Flag is nonzero, at most MaxRepeats times,
  // for iterative solvers that stop once converged. The flag is read before
  // each run, never inside a pass, so passes stay branch-free. StepList writes
  // the next run's flag.
  //
  // StepList: a util::TypeList of StepLike types.
  // A: the hosted Algorithm that owns Flag.
  // Flag: a policy::indexing::GlobalIndexing field, one value for the sim.
  // MaxRepeats: the most times StepList runs.
  // Config: the whole-sim config type (interface::SimConfig).
  // DtT: the timestep's type.
  // dt: the tick's length, in s.
  // config: the sim's config.
  // Example: context.StepWhile<Iteration, Solver, kContinue, 20>(dt, config);
  template <
      typename StepList,
      engine::AlgorithmLike A,
      typename A::Enum Flag,
      std::size_t MaxRepeats,
      typename Config,
      std::floating_point DtT>
  void StepWhile(DtT dt, const Config& config) const {
    const auto view = ViewFor<A>();
    using FlagT = typename decltype(view)::template Scalar<Flag>;
    for (std::size_t i = 0; i < MaxRepeats; ++i) {
      if (view.template Load<Flag, FlagT>(0).Value() == FlagT{0}) {
        return;
      }
      Step<StepList>(dt, config);
    }
  }

 private:
  TopologyTupleFor<Algorithms...> topologies_;      // one per ordering
  std::tuple<typename Algorithms::View...> views_;  // one per Algorithm
  ParityTupleFor<Algorithms...> parities_;          // one per buffer group
};

// Whether T is some SimContext<Algorithms...>: false here, true below.
template <typename T>
struct IsSimContext : std::false_type {};

// Any SimContext.
template <engine::AlgorithmLike... Algorithms>
struct IsSimContext<SimContext<Algorithms...>> : std::true_type {};

// Guarantees T is some SimContext<Algorithms...>, nominally: it can't be
// probed structurally, since TopologyFor and ViewFor are std::get on real
// tuples. A Step needn't name the pack, so it stays decoupled, and passing the
// wrong object fails cleanly at Step's own parameter.
template <typename T>
concept SimContextLike = IsSimContext<T>::value;

// SimContext<Algorithms...> from a util::TypeList<Algorithms...>, as
// registries hand them out (allocation::SimAllocatorFor likewise).
// Example: using Context = SimContextForT<RegisteredAlgorithms>;
template <typename List>
struct SimContextFor;

// The SimContext of one TypeList.
template <engine::AlgorithmLike... Algorithms>
struct SimContextFor<util::TypeList<Algorithms...>> {
  using Type = SimContext<Algorithms...>;
};

// The SimContext of a TypeList of Algorithms (SimContextFor).
template <typename List>
using SimContextForT = typename SimContextFor<List>::Type;

}  // namespace achilles::engine::context
