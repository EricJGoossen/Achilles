// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The sim clock: its steps.

#pragma once

#include <array>

#include "algorithms/clock/clock_data.hpp"
#include "algorithms/clock/clock_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/clock/sim_clock.hpp"
#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::clock {

// Ends a tick: the clock reaches the time the tick took the state to. Last in
// every integrator's list (step_lists.hpp), so everything in the tick reads
// the time it started from, and a tick that throws doesn't count.
// Example: context.Step<util::TypeList<..., clock::TickStep>>(dt, config);
struct TickStep {
  using FieldEnum = ClockField;

  // Advances the sim clock by dt.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // dt: the tick's length, in s.
  // Example: TickStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state,
      const auto& /*sim_config*/,
      ScalarOperationT dt
  ) {
    engine::op_invoker::Step(
        engine::op_invoker::Ops<engine::op_invoker::OpWalk<
            AdvanceClockOp,
            policy::traversal::GlobalTraversal>>{AdvanceClockOp(dt)},
        sim_state.template ViewFor<ClockView>(),
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>()
    );
  }
};

}  // namespace achilles::algorithms::clock
