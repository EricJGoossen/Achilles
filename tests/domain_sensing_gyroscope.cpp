// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Gyroscopes read through a real Simulation, on a body spinning at a known
// rate (support/spinner_scene.hpp).
#include <gtest/gtest.h>

#include "domain/sensing/gyroscope.hpp"
#include "interface/simulation.hpp"
#include "support/spinner_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::sensing::Gyroscope;
using achilles::interface::Simulation;
using achilles::test_support::kSpin;
using achilles::test_support::LoadSpinner;
using achilles::test_support::TempDir;

namespace {

constexpr float kDt = 0.002F;

void Steps(Simulation& sim, int count) {
  for (int i = 0; i < count; ++i) {
    sim.Step(kDt);
  }
}

// The spinning body of support/spinner_scene.hpp, loaded.
class Spinner : public ::testing::Test {
 protected:
  void SetUp() override { LoadSpinner(dir_, sim_); }

  TempDir dir_;
  Simulation sim_;
};

}  // namespace

// A gyro reads the spin in its own axes, turned by its mount.
TEST_F(Spinner, AGyroscopeReadsTheSpinInItsOwnAxes) {
  Steps(sim_, 100);
  const auto straight = sim_.Sensor<Gyroscope>("gyro").Read();
  EXPECT_NEAR(straight.value.Z(), kSpin, 1e-4F);
  EXPECT_NEAR(straight.value.X(), 0.0F, 1e-4F);
  const auto tilted = sim_.Sensor<Gyroscope>("gyro_tilted").Read();
  EXPECT_NEAR(tilted.value.Y(), kSpin, 1e-4F);
  EXPECT_NEAR(tilted.value.Z(), 0.0F, 1e-4F);
}
