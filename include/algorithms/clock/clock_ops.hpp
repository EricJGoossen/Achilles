// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Advances the sim clock by one tick.

#pragma once

#include <array>

#include "algorithms/clock/clock_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/clock/sim_clock.hpp"
#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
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

// Moves the sim clock forward by one tick.
// Example: Ops<OpWalk<AdvanceClockOp, GlobalTraversal>>{AdvanceClockOp(dt)}
struct AdvanceClockOp {
  using FieldEnum = ClockField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op advancing by `dt`.
  //
  // dt: the tick's length, in s.
  // Example: AdvanceClockOp op(0.002F);
  explicit AdvanceClockOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{ClockField::kClock, ArgIndex::kTarget},
  };

  // Advances the clock by dt.
  // Example: op(&clock);
  void operator()(domain::clock::SimClock* clock) const {
    domain::clock::Advance(clock, dt_);
  }

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(engine::spec::OpLike<AdvanceClockOp>);
static_assert(engine::spec::OpFitsViewLike<AdvanceClockOp, ClockView>);

}  // namespace achilles::algorithms::clock
