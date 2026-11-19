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

// Runs every actuator on the state the tick starts from, each kind over its
// own segment. It writes the torque half SwapTorqueStep is about to hand ABA,
// so it comes right before that: what a caller commanded since the last tick
// reaches this one. The joint state it reads is the integrator's result, fresh;
// anything ABA derives from it (a world pose, a body's velocity) is still the
// last evaluation's. What it reports is published with the sensors' readings
// (ReadStep).
struct DriveStep {
  using FieldEnum = AttachmentField;

  template <engine::context::SimContextLike SimStateT, typename Config>
  static void Step(
      const SimStateT& sim_state,
      const Config& /*sim_config*/,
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

// Runs every sensor on the sim's current state -- each pass one per kind, over
// its own segment (engine::op_invoker::SegmentOps): for a scanning kind, its
// Observe against every body; then every kind's Read. Then it publishes the
// outputs: the flip comes after the passes, so what the user reads once the
// tick returns is this tick's reading (the mirror of an input buffer like
// actuator torque, flipped before the passes that read it). Given the bodies'
// layout second, for the scanning passes to pair against.
struct ReadStep {
  using FieldEnum = AttachmentField;

  template <engine::context::SimContextLike SimStateT, typename Config>
  static void Step(
      const SimStateT& sim_state,
      const Config& /*sim_config*/,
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

// Once, at Init: starts every attachment (InitOp), then publishes the outputs
// that fills. Runs after the physics' setup, so a kind filling its output from
// its inputs sees the initial pose.
struct InitStep {
  using FieldEnum = AttachmentField;

  template <engine::context::SimContextLike SimStateT, typename Config>
  static void Step(
      const SimStateT& sim_state,
      const Config& /*sim_config*/,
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
