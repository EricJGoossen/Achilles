// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::CoulombFriction: a fixed effort lost against the
// motion, ramped in near rest.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/error/coulomb_friction.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::CoulombFriction;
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

// No friction level loses nothing.
TEST(CoulombFriction, ZeroLevelIsIdentity) {
  EXPECT_FLOAT_EQ(ApplyAt<CoulombFriction>({}, 3.0F, 1.0F), 1.0F);
}

// Smoothed through zero: no drag at rest, and its full size once moving.
TEST(CoulombFriction, RampsUpFromNothingAtRest) {
  const CoulombFriction::Params params{.level = 2.0F, .smoothing = 1.0F};
  EXPECT_FLOAT_EQ(ApplyAt<CoulombFriction>(params, 0.0F, 5.0F), 5.0F);
  EXPECT_NEAR(ApplyAt<CoulombFriction>(params, 100.0F, 5.0F), 3.0F, 1e-5F);
  EXPECT_NEAR(ApplyAt<CoulombFriction>(params, -100.0F, 5.0F), 7.0F, 1e-5F);
}
