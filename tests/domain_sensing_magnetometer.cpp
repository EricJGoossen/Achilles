// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Magnetometers read through a real Simulation, on a body spinning at a
// known rate (support/spinner_scene.hpp).
#include <gtest/gtest.h>

#include <cmath>

#include "domain/sensing/magnetometer.hpp"
#include "interface/simulation.hpp"
#include "support/spinner_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::sensing::Magnetometer;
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

// It reads the world's field in its own axes, turning as it spins.
TEST_F(Spinner, AMagnetometerReadsTheWorldFieldTurnedIntoTheBody) {
  Steps(sim_, 300);
  const auto reading = sim_.Sensor<Magnetometer>("mag").Read();
  const auto angle = static_cast<float>(kSpin * reading.sample_time);
  // The default field, (0.2, 0, -0.45), seen from a body turned `angle`.
  EXPECT_NEAR(reading.value.X(), 0.2F * std::cos(angle), 1e-3F);
  EXPECT_NEAR(reading.value.Y(), -0.2F * std::sin(angle), 1e-3F);
  EXPECT_NEAR(reading.value.Z(), -0.45F, 1e-4F);
}
