// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Velocity Verlet: its steps.

#pragma once

#include "algorithms/base/every_row_step.hpp"
#include "algorithms/sim_types.hpp"
#include "algorithms/verlet/verlet_data.hpp"
#include "algorithms/verlet/verlet_ops.hpp"
#include "engine/algorithm.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::verlet {

// Every row, forward, kLanes at a time: each Verlet pass is independent per
// row.
using ForwardBatched = policy::traversal::
    LinearTraversal<policy::traversal::Direction::kForward, kLanes>;

// One of Velocity Verlet's kicks, qd += qdd * (DtFraction * dt). One tick is
// the list algorithms::VelocityVerlet (step_lists.hpp): ABA, half kick, full
// drift, ABA at the new pose, half kick. Second order for position-dependent
// forces; velocity-dependent bias terms are evaluated at the half-kicked
// velocity, so they aren't (algorithms/midpoint is).
// Example: KickStep<std::ratio<1, 2>>::Step(sim_state, config, dt);
template <typename DtFraction>
struct KickStep : base::EveryRowStep<KickStep<DtFraction>, VerletAlgorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding KickVelocityOp over DtFraction * dt.
  // Example: auto ops = KickStep<std::ratio<1, 2>>::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<KickVelocityOp, ForwardBatched>>{
        KickVelocityOp(dt * util::kRatioValueV<ScalarOperationT, DtFraction>)
    };
  }
};

// Velocity Verlet's drift, q = q * Exp(S qd dt), over the whole tick.
// Example: DriftStep::Step(sim_state, config, dt);
struct DriftStep : base::EveryRowStep<DriftStep, VerletAlgorithm> {
  // The step's one op.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding DriftPositionOp.
  // Example: auto ops = DriftStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    using engine::op_invoker::OpWalk;
    return engine::op_invoker::Ops<OpWalk<DriftPositionOp, ForwardBatched>>{
        DriftPositionOp(dt)
    };
  }
};

}  // namespace achilles::algorithms::verlet
