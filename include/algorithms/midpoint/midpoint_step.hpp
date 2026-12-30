// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implicit midpoint: its steps.

#pragma once

#include "algorithms/base/every_row_step.hpp"
#include "algorithms/midpoint/midpoint_data.hpp"
#include "algorithms/midpoint/midpoint_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/algorithm.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::midpoint {

// Every row, forward, kLanes at a time: each midpoint pass is independent per
// row.
using ForwardBatched = policy::traversal::
    LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

// Implicit midpoint's first stage: snapshots (q_n, qd_n) and seeds the
// estimate qd_{n+1} = qd_n. One tick is the list algorithms::ImplicitMidpoint
// (step_lists.hpp): BeginStep, a fixed number of (TrialStep, ABA, UpdateStep)
// iterations, then CommitStep. Evaluating ABA at the time-centered state keeps
// the energy error bounded under velocity-dependent bias terms, where Euler
// and Verlet don't; each iteration costs one ABA.
// Example: BeginStep::Step(sim_state, config, dt);
struct BeginStep : base::EveryRowStep<BeginStep, MidpointAlgorithm> {
  // The step's one op.
  //
  // Returns: Ops holding BeginStepOp.
  // Example: auto ops = BeginStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<BeginStepOp, ForwardBatched>>{
        BeginStepOp()
    };
  }
};

// Writes the midpoint trial for the current estimate where ABA reads it.
// Example: TrialStep::Step(sim_state, config, dt);
struct TrialStep : base::EveryRowStep<TrialStep, MidpointAlgorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding MidpointTrialOp.
  // Example: auto ops = TrialStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<MidpointTrialOp, ForwardBatched>>{
        MidpointTrialOp(dt)
    };
  }
};

// Folds ABA's qdd at the trial back into the estimate of qd_{n+1}.
// Example: UpdateStep::Step(sim_state, config, dt);
struct UpdateStep : base::EveryRowStep<UpdateStep, MidpointAlgorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding UpdateNextVelocityOp.
  // Example: auto ops = UpdateStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<
        OpWalk<UpdateNextVelocityOp, ForwardBatched>>{UpdateNextVelocityOp(dt)};
  }
};

// Commits (q_{n+1}, qd_{n+1}) from the converged estimate.
// Example: CommitStep::Step(sim_state, config, dt);
struct CommitStep : base::EveryRowStep<CommitStep, MidpointAlgorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding CommitOp.
  // Example: auto ops = CommitStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<CommitOp, ForwardBatched>>{CommitOp(dt
    )};
  }
};

}  // namespace achilles::algorithms::midpoint
