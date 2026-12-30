// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::clock::AdvanceClockOp: one tick on the sim's clock.
#include <gtest/gtest.h>

#include "algorithms/clock/clock_ops.hpp"
#include "domain/clock/sim_clock.hpp"

using achilles::algorithms::clock::AdvanceClockOp;
using achilles::domain::clock::SimClock;

// Each call adds dt and counts the tick.
TEST(AdvanceClockOp, AddsATickOfDt) {
  SimClock clock;
  const AdvanceClockOp op(0.25F);
  op(&clock);
  op(&clock);
  EXPECT_DOUBLE_EQ(clock.time, 0.5);
  EXPECT_EQ(clock.tick, 2U);
}
