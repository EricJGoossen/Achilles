// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Runge-Kutta 4: its steps.

#pragma once

#include "algorithms/base/every_row_step.hpp"
#include "algorithms/rk4/rk4_data.hpp"
#include "algorithms/rk4/rk4_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/algorithm.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::rk4 {

// Every row, forward, kLanes at a time: each RK4 pass is independent per row.
using ForwardBatched = policy::traversal::
    LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

// Classical RK4's first stage: snapshots (q_n, qd_n) and zeroes both sums.
// One tick is the list algorithms::RungeKutta4 (step_lists.hpp): BeginStep,
// then per stage ABA and AccumulateStep, plus AdvanceStep for stages 1-3,
// then CommitStep. Four ABAs per tick, fourth order, but not symplectic: its
// energy error drifts slowly where midpoint's stays bounded. Positions compose
// on SE(3), exact for single-axis joints; multi-axis joints lose the
// fourth-order claim.
// Example: BeginStep::Step(sim_state, config, dt);
struct BeginStep : base::EveryRowStep<BeginStep, RK4Algorithm> {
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

// Adds Weight * (k_v, k_a) of the stage ABA just evaluated into the sums.
// Example: AccumulateStep<std::ratio<2>>::Step(sim_state, config, dt);
template <typename Weight>
struct AccumulateStep
    : base::EveryRowStep<AccumulateStep<Weight>, RK4Algorithm> {
  // The step's one op.
  //
  // Returns: Ops holding AccumulateStageOp with Weight.
  // Example: auto ops = AccumulateStep<std::ratio<2>>::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<AccumulateStageOp, ForwardBatched>>{
        AccumulateStageOp(util::kRatioValueV<ScalarOperationT, Weight>)
    };
  }
};

// Writes the next stage's state, advanced from (q_n, qd_n) by the previous
// stage's derivatives over DtFraction * dt.
// Example: AdvanceStep<std::ratio<1, 2>>::Step(sim_state, config, dt);
template <typename DtFraction>
struct AdvanceStep : base::EveryRowStep<AdvanceStep<DtFraction>, RK4Algorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding AdvanceStageOp over DtFraction * dt.
  // Example: auto ops = AdvanceStep<std::ratio<1, 2>>::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<AdvanceStageOp, ForwardBatched>>{
        AdvanceStageOp(dt * util::kRatioValueV<ScalarOperationT, DtFraction>)
    };
  }
};

// Blends the sums into (q_{n+1}, qd_{n+1}).
// Example: CommitStep::Step(sim_state, config, dt);
struct CommitStep : base::EveryRowStep<CommitStep, RK4Algorithm> {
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

}  // namespace achilles::algorithms::rk4
