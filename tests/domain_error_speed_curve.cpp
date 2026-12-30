// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::SpeedCurve: a motor's effort limited by its
// torque-speed line.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/error/speed_curve.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::SpeedCurve;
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

// A motor given no curve passes its effort through.
TEST(SpeedCurve, ZeroStallIsNoCurve) {
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>({}, 100.0F, 50.0F), 50.0F);
}

// At rest the most a motor gives is its stall, pushing either way.
TEST(SpeedCurve, AtRestTheLimitIsTheStallEitherWay) {
  const SpeedCurve::Params params{.stall = 10.0F, .free_rate = 5.0F};
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 0.0F, 20.0F), 10.0F);
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 0.0F, -20.0F), -10.0F);
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 0.0F, 3.0F), 3.0F);
}

// Less is available with the motion, and more against it.
TEST(SpeedCurve, TheLimitsShiftWithTheRate) {
  const SpeedCurve::Params params{.stall = 10.0F, .free_rate = 5.0F};
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 2.5F, 20.0F), 5.0F);
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 2.5F, -20.0F), -15.0F);
}

// At its free speed a motor has no effort left to give.
TEST(SpeedCurve, NoEffortIsLeftAtTheFreeRate) {
  const SpeedCurve::Params params{.stall = 10.0F, .free_rate = 5.0F};
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 5.0F, 20.0F), 0.0F);
}

// Past the free rate even a forward command is pushed backward.
TEST(SpeedCurve, PastTheFreeRateTheEffortReverses) {
  const SpeedCurve::Params params{.stall = 10.0F, .free_rate = 5.0F};
  EXPECT_FLOAT_EQ(ApplyAt<SpeedCurve>(params, 10.0F, 3.0F), -10.0F);
}
