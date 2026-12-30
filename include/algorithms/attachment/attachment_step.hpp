// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Runs every sensor and actuator kind, and starts them at init.
// Doc: docs/code/algorithms_attachment_attachment_step.md

#pragma once

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/attachment/attachment_ops.hpp"
#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::attachment {

// Runs every actuator on the tick's starting state, each kind over its own
// segment. It writes the torque half SwapTorqueStep hands ABA next, so what a
// caller commanded since the last tick reaches this one. Joint state is fresh;
// what ABA derives from it is the last evaluation's. Its outputs publish with
// the sensors' (ReadStep).
// Example: DriveStep::Step(sim_state, config, dt);
struct DriveStep {
  using FieldEnum = AttachmentField;

  // Runs every actuator kind's DriveOp.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // dt: the tick's length, in s.
  // Example: DriveStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const auto& /*sim_config*/,
      ScalarOperationT dt
  ) {
    engine::op_invoker::Step(
        engine::op_invoker::SegmentOps<
            DriveOp,
            attachment_kinds::AttachmentKinds,
            policy::traversal::LinkedSegmentTraversal,
            attachment_kinds::IsActuator>(dt),
        sim_state.template ViewFor<AttachmentView>(),
        sim_state.template TopologyFor<attachment_kinds::AttachmentOrdering>()
    );
  }
};

// Runs every sensor on the current state: each scanning kind's Observe
// against every body, then every kind's Read, each over its own segment. Then
// flips the output buffer, so what the user reads after the tick is this
// tick's reading.
// Example: ReadStep::Step(sim_state, config, dt);
struct ReadStep {
  using FieldEnum = AttachmentField;

  // Runs every sensor kind's passes, then publishes.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // dt: the tick's length, in s.
  // Example: ReadStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const auto& /*sim_config*/,
      ScalarOperationT dt
  ) {
    engine::op_invoker::Step(
        engine::op_invoker::JoinOps(
            engine::op_invoker::SegmentOps<
                ObserveOp,
                attachment_kinds::AttachmentKinds,
                policy::traversal::LinkedSegmentScanTraversal,
                attachment_kinds::ScansScene>(dt),
            engine::op_invoker::SegmentOps<
                ReadOp,
                attachment_kinds::AttachmentKinds,
                policy::traversal::LinkedSegmentTraversal,
                attachment_kinds::IsSensor>(dt)
        ),
        sim_state.template ViewFor<AttachmentView>(),
        sim_state.template TopologyFor<attachment_kinds::AttachmentOrdering>(),
        sim_state.template LayoutFor<policy::ordering::TopologicalOrdering>()
    );
    sim_state.template FlipParity<AttachmentOutputSlot>();
  }
};

// Once, at Init: starts every attachment (InitOp), then publishes what that
// filled. Runs after the physics' setup, so a kind filling its output from its
// inputs sees the initial pose.
// Example: InitStep::Step(sim_state, config, dt);
struct InitStep {
  using FieldEnum = AttachmentField;

  // Runs every kind's InitOp, then publishes.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // Example: InitStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const auto& /*sim_config*/,
      ScalarOperationT /*dt*/
  ) {
    engine::op_invoker::Step(
        engine::op_invoker::SegmentOps<
            InitOp,
            attachment_kinds::AttachmentKinds,
            policy::traversal::LinkedSegmentTraversal>(),
        sim_state.template ViewFor<AttachmentView>(),
        sim_state.template TopologyFor<attachment_kinds::AttachmentOrdering>()
    );
    sim_state.template FlipParity<AttachmentOutputSlot>();
  }
};

}  // namespace achilles::algorithms::attachment
