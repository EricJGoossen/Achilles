// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A base for steps that run their ops over every row of their algorithm's
// view.

#pragma once

#include <concepts>

#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"

namespace achilles::algorithms::base {

// The common step shape (engine::spec::StepLike): one op_invoker::Step over
// every row of AlgorithmT's View, running the Ops Derived::MakeOps(config, dt)
// builds. Each walk is handed view.Size(), so it fits LinearTraversal walks; a
// step needing a tree, several Views or several calls writes its own Step
// (aba_step.hpp).
// Example:
//   struct VelocityStep : base::EveryRowStep<VelocityStep, EulerAlgorithm> {
//     static auto MakeOps(const auto&, ScalarOperationT dt) {
//       return Ops<OpWalk<IntegrateVelocityOp, Linear>>{
//           IntegrateVelocityOp(dt)};
//     }
//   };
template <typename Derived, engine::AlgorithmLike AlgorithmT>
struct EveryRowStep {
  using FieldEnum = typename AlgorithmT::Enum;

  // Runs Derived's Ops over every row of AlgorithmT's View.
  //
  // SimStateT: the SimContext type.
  // DtT: the timestep's type.
  // sim_state: the sim.
  // config: the sim's config.
  // dt: the tick's length, in s.
  // Example: VelocityStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT, std::floating_point DtT>
  static void Step(const SimStateT& sim_state, const auto& config, DtT dt) {
    const auto view = sim_state.template ViewFor<AlgorithmT>();
    engine::op_invoker::Step(Derived::MakeOps(config, dt), view, view.Size());
  }
};

}  // namespace achilles::algorithms::base
