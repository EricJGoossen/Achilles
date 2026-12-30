// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The broad phase: its steps.

#pragma once

#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/broad_phase/broad_phase_ops.hpp"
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
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::broad_phase {

// Runs the broad phase: ComputeSweptBoxBoundsOp linearly over every body (a
// body's bound needs only its own world pose), then TestBoundsOverlapOp over
// every lane group of CollisionPairs, reading the bounds just written. A pure
// function of this tick's pose.
// Example: BroadPhaseStep::Step(sim_state, config, dt);
struct BroadPhaseStep {
  using FieldEnum = BroadPhaseField;

  // Every body row, forward, kLanes at a time.
  using ForwardBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;
  // Every lane group of pairs, forward.
  using PairBatched = policy::traversal::
      PairTraversal<policy::traversal::Direction::kForward, kLanes>;

  // Bounds every body, then marks every overlapping candidate pair.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // sim_config: unused.
  // dt: unused.
  // Example: BroadPhaseStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state, const auto& sim_config, ScalarOperationT dt
  ) {
    (void)sim_config;
    (void)dt;
    using engine::op_invoker::OpWalk;

    const auto view = sim_state.template ViewFor<BroadPhaseView>();
    const BroadPhaseTopology& topology =
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>();
    const domain::topology::PairTopology& pairs =
        sim_state.template TopologyFor<row_sets::CollisionPairs>();

    engine::op_invoker::Step(
        engine::op_invoker::Ops<
            OpWalk<ComputeSweptBoxBoundsOp, ForwardBatched>,
            OpWalk<TestBoundsOverlapOp, PairBatched>>{
            ComputeSweptBoxBoundsOp{}, TestBoundsOverlapOp{}
        },
        view,
        topology,
        pairs
    );
  }
};

}  // namespace achilles::algorithms::broad_phase
