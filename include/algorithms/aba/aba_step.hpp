// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ABA's steps: the three dynamics passes, and the torque swap.
// Doc: docs/code/algorithms_aba_aba_step.md

#pragma once

#include "aba_data.hpp"
#include "aba_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/algorithm.hpp"
#include "engine/allocation/sim_allocator.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/spec/step_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"

namespace achilles::algorithms::aba {

// One full articulated-body solve: the velocity, inertia and acceleration
// passes over TopologicalOrdering's tree. Config seeds the base row:
// world_base_transform and base_velocity, and base_acceleration (-gravity for
// a fixed base). Each pass seeds the base-row state it reads itself
// (aba_ops.hpp), so no separate seed pass exists. ABA solves for qdd; it
// doesn't integrate.
// Example: ABAStep::Step(sim_state, config, dt);
struct ABAStep {
  using FieldEnum = ABAField;

  // Root to leaves, one lane group at a time. Every ABA op runs on batches, so
  // the tree walks lane groups of the topology, not raw rows (Stride = kLanes).
  using ForwardBatched = policy::traversal::
      TreeTraversal<policy::traversal::Direction::kForward, kLanes>;
  // Leaves to root, one lane group at a time.
  using BackwardBatched = policy::traversal::
      TreeTraversal<policy::traversal::Direction::kBackward, kLanes>;

  // Solves every joint's acceleration from its state and torque.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // sim_config: the sim's config, for the base row's seed state.
  // dt: unused.
  // Example: ABAStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const ABAConfig& sim_config,
      ScalarOperationT dt
  ) {
    (void)dt;
    using engine::op_invoker::OpWalk;

    const auto view = sim_state.template ViewFor<ABAView>();
    const ABATopology& topology =
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>();

    engine::op_invoker::Step(
        engine::op_invoker::Ops<
            OpWalk<PropagateVelocityOp, ForwardBatched>,
            OpWalk<PropagateInertiaOp, BackwardBatched>,
            OpWalk<PropagateAccelerationOp, ForwardBatched>>{
            PropagateVelocityOp(
                sim_config.world_base_transform, sim_config.base_velocity
            ),
            PropagateInertiaOp{},
            PropagateAccelerationOp(sim_config.base_acceleration)
        },
        view,
        topology
    );
  }
};

// Swaps kJointTorque's halves: what actuators accumulated becomes what ABA
// reads, and the half ABA read is zeroed for the actuators. Once per tick, at
// the start of every integrator's list (step_lists.hpp), however many times
// the list runs ABA.
// Example: SwapTorqueStep::Step(sim_state, config, dt);
struct SwapTorqueStep {
  using FieldEnum = ABAField;
  // Every row, forward, kLanes at a time.
  using LinearBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  // Flips the torque parity and zeroes the new write half.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // Example: SwapTorqueStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const auto& /*sim_config*/,
      ScalarOperationT /*dt*/
  ) {
    sim_state.template FlipParity<JointTorqueSlot>();
    engine::op_invoker::Step(
        engine::op_invoker::Ops<
            engine::op_invoker::OpWalk<ZeroJointTorqueOp, LinearBatched>>{{}},
        sim_state.template ViewFor<ABAView>(),
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>()
    );
  }
};

}  // namespace achilles::algorithms::aba
