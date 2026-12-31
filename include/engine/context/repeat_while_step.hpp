// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A step list repeated while a whole-sim flag says to, for iterative solvers
// that stop early once converged.
// Doc: docs/code/engine_context_repeat_while_step.md

#pragma once

#include <concepts>
#include <cstddef>

#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"

namespace achilles::engine::context {

// A Step that runs the step list Body up to MaxRepeats times, stopping as soon
// as AlgorithmT's global field Flag reads zero. The flag is read between
// repeats, never inside a pass, so every pass stays branch-free; what varies
// is how many times the list runs. Body's last Step writes the flag. With the
// flag never clearing, this is RepeatListT<Body, MaxRepeats>.
// Example: RepeatWhileStep<Iteration, SolverAlgorithm, Field::kContinue, 20>
template <
    typename Body,
    engine::AlgorithmLike AlgorithmT,
    typename AlgorithmT::Enum Flag,
    std::size_t MaxRepeats>
struct RepeatWhileStep {
  using FieldEnum = typename AlgorithmT::Enum;

  // Runs Body until the flag clears or MaxRepeats runs have happened.
  //
  // SimStateT: the SimContext type.
  // Config: the whole-sim config type.
  // DtT: the timestep's type.
  // sim_state: the context every Step in Body runs over.
  // config: the sim's config, passed through to Body.
  // dt: the tick's length, in s, passed through to Body.
  // Example: RepeatWhileStep<Body, A, kFlag, 20>::Step(sim_state, config, dt);
  template <SimContextLike SimStateT, typename Config, std::floating_point DtT>
  static void Step(const SimStateT& sim_state, const Config& config, DtT dt) {
    const auto view = sim_state.template ViewFor<AlgorithmT>();
    using FlagT = typename decltype(view)::template Scalar<Flag>;
    for (std::size_t i = 0; i < MaxRepeats; ++i) {
      if (view.template Load<Flag, FlagT>(0).Value() == FlagT{0}) {
        return;
      }
      sim_state.template Step<Body>(dt, config);
    }
  }
};

}  // namespace achilles::engine::context
