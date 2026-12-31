// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The narrow phase: its steps.

#pragma once

#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_ops.hpp"
#include "algorithms/row_sets/collision_pairs.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "policy/scan/pair_scan.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/gated_pair_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"

namespace achilles::algorithms::narrow_phase {

// Runs ComputeSweptBoxContactOp over the same pairs and stride the broad
// phase's pair test ran, so each call lines up with the kBoundsOverlap word
// written for it, but only on lane groups with a candidate in that word. The
// rest have no contact to find, so ClearContactsOp, over every group, clears
// their bits instead: a wall pairs with every body, so most groups have no
// candidate on most ticks. Another shape-type pair would add its own Op here,
// writing the same contact fields. A pure function of this tick's pose.
// Example: NarrowPhaseStep::Step(sim_state, config, dt);
struct NarrowPhaseStep {
  using FieldEnum = NarrowPhaseField;

  // Every lane group of pairs, forward.
  using PairBatched = policy::traversal::
      PairTraversal<policy::traversal::Direction::kForward, kLanes>;
  // Every lane group of pairs with a candidate, forward.
  using GatedPairBatched = policy::traversal::
      GatedPairTraversal<policy::traversal::Direction::kForward, kLanes>;

  // Computes every candidate pair's contacts.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // sim_config: unused.
  // dt: unused.
  // Example: NarrowPhaseStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state, const auto& sim_config, ScalarOperationT dt
  ) {
    (void)sim_config;
    (void)dt;
    using engine::op_invoker::OpWalk;

    const auto view = sim_state.template ViewFor<NarrowPhaseView>();
    const NarrowPhaseTopology& topology =
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>();
    const domain::topology::PairTopology& pairs =
        sim_state.template TopologyFor<row_sets::CollisionPairs>();

    engine::op_invoker::Step(
        engine::op_invoker::Ops<
            OpWalk<ClearContactsOp, PairBatched>,
            OpWalk<ComputeSweptBoxContactOp, GatedPairBatched>>{
            ClearContactsOp{}, ComputeSweptBoxContactOp{}
        },
        view,
        topology,
        pairs,
        policy::scan::MakePairGate<NarrowPhaseField::kBoundsOverlap>(view)
    );
  }
};

}  // namespace achilles::algorithms::narrow_phase
