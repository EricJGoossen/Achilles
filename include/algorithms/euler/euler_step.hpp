// The Euler steps, run in that order by semi-implicit Euler's tick list.
#pragma once

#include "algorithms/base/every_row_step.hpp"
#include "algorithms/euler/euler_data.hpp"
#include "algorithms/euler/euler_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/algorithm.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::euler {

// Runs one velocity-integration step over every row of EulerView (see
// base::EveryRowStep). Unlike ABA, the kick has no JointTopology to look up --
// IntegrateVelocityOp reads/writes each row independently, so
// ForwardBatched below is a LinearTraversal driven by view.Size() rather
// than a TreeTraversal driven by a topology.
struct VelocityStep : base::EveryRowStep<VelocityStep, EulerAlgorithm> {
  using ForwardBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<IntegrateVelocityOp, ForwardBatched>>{
        IntegrateVelocityOp(dt)
    };
  }
};

// Runs one position-integration step over every row of EulerView (see
// base::EveryRowStep). Like the kick, the position update has no JointTopology
// of its own -- IntegratePositionOp reads/writes each row independently
// (composing each joint's own pose forward by its own velocity, with no
// parent/child dependency), so ForwardBatched below is a LinearTraversal driven
// by view.Size() rather than a TreeTraversal driven by a topology.
struct PositionStep : base::EveryRowStep<PositionStep, EulerAlgorithm> {
  using ForwardBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<IntegratePositionOp, ForwardBatched>>{
        IntegratePositionOp(dt)
    };
  }
};

}  // namespace achilles::algorithms::euler
