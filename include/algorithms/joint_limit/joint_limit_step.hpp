// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The joint limit detector: its steps.

#pragma once

#include "algorithms/joint_limit/joint_limit_data.hpp"
#include "algorithms/joint_limit/joint_limit_ops.hpp"
#include "algorithms/sim_types.hpp"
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

namespace achilles::algorithms::joint_limit {

// Runs DetectJointLimitOp over every joint. Each joint's rows depend only on
// its own q, so the walk is linear over TopologicalOrdering's topology. A pure
// function of this tick's pose, like the rest of the collision pipeline.
// Example: JointLimitStep::Step(sim_state, config, dt);
struct JointLimitStep {
  using FieldEnum = JointLimitField;

  // Every row, forward, kLanes at a time.
  using LinearBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  // Detects every joint's limits.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // sim_config: unused.
  // dt: unused.
  // Example: JointLimitStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state, const auto& sim_config, ScalarOperationT dt
  ) {
    (void)sim_config;
    (void)dt;
    using engine::op_invoker::OpWalk;

    const auto view = sim_state.template ViewFor<JointLimitView>();
    const JointLimitTopology& topology =
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>();

    engine::op_invoker::Step(
        engine::op_invoker::Ops<OpWalk<DetectJointLimitOp, LinearBatched>>{
            DetectJointLimitOp{}
        },
        view,
        topology
    );
  }
};

}  // namespace achilles::algorithms::joint_limit
