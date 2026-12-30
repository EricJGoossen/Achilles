// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::ViscousFriction: effort lost in proportion to the
// rate.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/error/viscous_friction.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::ViscousFriction;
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

// Friction grows with speed and always opposes the motion.
TEST(ViscousFriction, OpposesTheRateInProportion) {
  const ViscousFriction::Params params{2.0F};
  EXPECT_FLOAT_EQ(ApplyAt<ViscousFriction>(params, 3.0F, 10.0F), 4.0F);
  EXPECT_FLOAT_EQ(ApplyAt<ViscousFriction>(params, -3.0F, 10.0F), 16.0F);
}
