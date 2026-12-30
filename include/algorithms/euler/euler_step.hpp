// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// Integrates every row's velocity by its acceleration (base::EveryRowStep).
// Each row is independent, so the walk is a LinearTraversal over view.Size(),
// not a tree.
// Example: context.Step<util::TypeList<..., euler::VelocityStep>>(dt, config);
struct VelocityStep : base::EveryRowStep<VelocityStep, EulerAlgorithm> {
  // Every row, forward, kLanes at a time.
  using ForwardBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding IntegrateVelocityOp.
  // Example: auto ops = VelocityStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<IntegrateVelocityOp, ForwardBatched>>{
        IntegrateVelocityOp(dt)
    };
  }
};

// Composes every row's pose forward by its velocity (base::EveryRowStep). No
// row depends on its parent, so the walk is a LinearTraversal over
// view.Size(), not a tree.
// Example: context.Step<util::TypeList<..., euler::PositionStep>>(dt, config);
struct PositionStep : base::EveryRowStep<PositionStep, EulerAlgorithm> {
  // Every row, forward, kLanes at a time.
  using ForwardBatched = policy::traversal::
      LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding IntegratePositionOp.
  // Example: auto ops = PositionStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<IntegratePositionOp, ForwardBatched>>{
        IntegratePositionOp(dt)
    };
  }
};

}  // namespace achilles::algorithms::euler
