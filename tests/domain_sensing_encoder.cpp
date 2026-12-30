// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Encoders read through a real Simulation, on a body spinning at a known
// rate (support/spinner_scene.hpp).
#include <gtest/gtest.h>

#include <numbers>

#include "domain/sensing/encoder.hpp"
#include "interface/simulation.hpp"
#include "support/spinner_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::sensing::Encoder;
using achilles::interface::Simulation;
using achilles::test_support::kSpin;
using achilles::test_support::LoadSpinner;
using achilles::test_support::TempDir;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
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

// A multi-turn encoder keeps counting past pi instead of wrapping.
TEST_F(Spinner, AMultiTurnEncoderUnwrapsPastHalfATurn) {
  Steps(sim_, 1000);  // 2 s: 4 rad, past pi
  const auto reading = sim_.Sensor<Encoder>("multi").Read();
  EXPECT_NEAR(reading.value.position, kSpin * reading.sample_time, 1e-3F);
  EXPECT_GT(reading.value.position, kPi);
  EXPECT_NEAR(reading.value.velocity, kSpin, 1e-4F);
}

// A single-turn encoder wraps into one turn, as the hardware does.
TEST_F(Spinner, ASingleTurnEncoderWrapsIntoOneTurn) {
  Steps(sim_, 1000);
  const auto multi = sim_.Sensor<Encoder>("multi").Read();
  const auto single = sim_.Sensor<Encoder>("single").Read();
  EXPECT_LE(single.value.position, kPi);
  EXPECT_GT(single.value.position, -kPi);
  EXPECT_NEAR(
      single.value.position, multi.value.position - (2.0F * kPi), 1e-3F
  );
}
