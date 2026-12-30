// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::clock::TickStep: the end of a tick, the clock moved on
// by its dt.
#include <gtest/gtest.h>

#include "algorithms/clock/clock_step.hpp"
#include "interface/sim_config.hpp"
#include "interface/simulation.hpp"
#include "support/shaft_scene.hpp"
#include "support/temp_dir.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::clock::TickStep;
using achilles::interface::SimConfig;
using achilles::interface::Simulation;
using achilles::test_support::LoadShaft;
using achilles::test_support::TempDir;

// Each TickStep is one tick of its dt on the sim's one clock: what
// Simulation::Time and StepCount report.
TEST(TickStep, AdvancesTheSimsClockByOneTick) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "angular", "");
  using Tick = achilles::util::TypeList<TickStep>;
  sim.Context().Step<Tick>(0.25F, SimConfig{});
  sim.Context().Step<Tick>(0.25F, SimConfig{});
  EXPECT_DOUBLE_EQ(sim.Time(), 0.5);
  EXPECT_EQ(sim.StepCount(), 2U);
}
