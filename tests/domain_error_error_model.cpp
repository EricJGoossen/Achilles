// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::ErrorModel: a sensor's whole error pipeline, its
// stages applied in datasheet order.
#include <gtest/gtest.h>

#include <cstdint>

#include "domain/error/effect_contract.hpp"
#include "domain/error/error_model.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::ErrorModel;
using achilles::domain::error::Vec3;
using achilles::domain::random::CounterRng;

namespace {

constexpr float kDt = 0.01F;

// One application of effect E to `value`, at tick `tick`.
template <typename E, typename V>
V ApplyOnce(
    const typename E::Params& params,
    typename E::State& state,
    const V& value,
    std::uint64_t tick = 0
) {
  CounterRng rng(1, tick);
  return E::Apply(params, state, rng, kDt, value);
}

}  // namespace

// ---------------------------------------------------------------------------
// Each stage on its own
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// ErrorModel
// ---------------------------------------------------------------------------

// A sensor given no error settings reads the truth.
TEST(ErrorModel, DefaultParamsAreAnIdealSensor) {
  ErrorModel<Vec3>::Params params;
  ErrorModel<Vec3>::State state;
  const Vec3 out =
      ApplyOnce<ErrorModel<Vec3>>(params, state, Vec3(1.0F, -2.0F, 3.0F));
  EXPECT_FLOAT_EQ(out.X(), 1.0F);
  EXPECT_FLOAT_EQ(out.Y(), -2.0F);
  EXPECT_FLOAT_EQ(out.Z(), 3.0F);
}

// Gain, then bias, then range, then resolution: (2 * 1.5 + 1) clamped to 3,
// then rounded to a step of 2 -- 4 if the range came after resolution.
TEST(ErrorModel, AppliesItsStagesInTheDatasheetOrder) {
  ErrorModel<float>::Params params;
  params.scale.error = 0.5F;
  params.bias.bias = 1.0F;
  params.range.limit = 3.0F;
  params.resolution.resolution = 2.0F;
  ErrorModel<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<ErrorModel<float>>(params, state, 2.0F), 4.0F);

  params.range.limit = 2.5F;
  ErrorModel<float>::State clamped;
  EXPECT_FLOAT_EQ(ApplyOnce<ErrorModel<float>>(params, clamped, 2.0F), 2.0F);
}

// Noise depends only on the tick: what makes a run repeat.
TEST(ErrorModel, TheSameTickGivesTheSameNoise) {
  ErrorModel<float>::Params params;
  params.noise.density = 0.1F;
  ErrorModel<float>::State a;
  ErrorModel<float>::State b;
  EXPECT_FLOAT_EQ(
      ApplyOnce<ErrorModel<float>>(params, a, 0.0F, 9),
      ApplyOnce<ErrorModel<float>>(params, b, 0.0F, 9)
  );
}

// Per-sample noise is wired into the pipeline, not just defined.
TEST(ErrorModel, PerSampleNoiseIsOneOfItsStages) {
  ErrorModel<float>::Params params;
  params.sample_noise.sigma = 0.5F;
  ErrorModel<float>::State state;
  EXPECT_NE(ApplyOnce<ErrorModel<float>>(params, state, 1.0F), 1.0F);
}

// ---------------------------------------------------------------------------
// Per-sample noise
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The effects that depend on the rate
// ---------------------------------------------------------------------------
