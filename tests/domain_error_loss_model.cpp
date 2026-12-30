// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::LossModel: an actuator's losses, applied in order.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/error/loss_model.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::LossModel;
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

// An actuator given no loss settings delivers all its effort.
TEST(LossModel, DefaultParamsLoseNothing) {
  EXPECT_FLOAT_EQ(ApplyAt<LossModel>({}, 3.0F, 10.0F), 10.0F);
}

// Friction comes off first, and the transmission loses a share of the rest.
TEST(LossModel, FrictionComesOffBeforeTheTransmission) {
  LossModel::Params params;
  params.viscous.coefficient = 1.0F;
  params.transmission.efficiency = 0.5F;
  EXPECT_FLOAT_EQ(ApplyAt<LossModel>(params, 2.0F, 10.0F), 4.0F);
}
