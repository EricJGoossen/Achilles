// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::TransmissionLoss: effort lost to a gearbox's
// efficiency while driving the load.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/error/transmission_loss.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::TransmissionLoss;
using achilles::domain::random::CounterRng;

namespace {

constexpr float kDt = 0.01F;  // s per sample

// One application of rate effect E to `value`, at `rate`.
template <typename E>
float ApplyAt(const typename E::Params& params, float rate, float value) {
  typename E::State state;
  CounterRng rng(1, 0);
  return E::Apply(params, state, rng, kDt, rate, value);
}

}  // namespace

// A gearbox loses effort driving the load, not being back-driven.
TEST(TransmissionLoss, LosesEffortOnlyWhenDrivingTheLoad) {
  const TransmissionLoss::Params params{0.9F};
  EXPECT_FLOAT_EQ(ApplyAt<TransmissionLoss>(params, 1.0F, 10.0F), 9.0F);
  EXPECT_FLOAT_EQ(ApplyAt<TransmissionLoss>(params, -1.0F, -10.0F), -9.0F);
  EXPECT_FLOAT_EQ(ApplyAt<TransmissionLoss>(params, -1.0F, 10.0F), 10.0F);
}
