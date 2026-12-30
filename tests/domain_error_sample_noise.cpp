// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::SampleNoise: per-sample white noise of a fixed
// sigma, whatever the rate.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/effect_contract.hpp"
#include "domain/error/sample_noise.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::SampleNoise;
using achilles::domain::error::Vec3;
using achilles::domain::random::CounterRng;

namespace {

constexpr float kDt = 0.01F;  // s per sample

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

// The standard deviation of `sigma` SampleNoise around 0, sampled every `dt`.
float SampleNoiseDeviation(float sigma, float dt) {
  constexpr int kSamples = 20000;
  SampleNoise<float>::Params params{sigma};
  SampleNoise<float>::State state;
  double sum_squares = 0.0;
  for (int i = 0; i < kSamples; ++i) {
    CounterRng rng(1, static_cast<std::uint64_t>(i));
    const float sample =
        SampleNoise<float>::Apply(params, state, rng, dt, 0.0F);
    sum_squares += static_cast<double>(sample) * sample;
  }
  return static_cast<float>(std::sqrt(sum_squares / kSamples));
}

}  // namespace

// No sigma adds nothing.
TEST(SampleNoise, ZeroSigmaIsIdentity) {
  SampleNoise<float>::Params params;
  SampleNoise<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<SampleNoise<float>>(params, state, 2.0F), 2.0F);
}

// Unlike GaussianNoise's density, sigma doesn't depend on the sample rate.
TEST(SampleNoise, SigmaIsTheDeviationWhateverTheRate) {
  EXPECT_NEAR(SampleNoiseDeviation(0.5F, 0.001F), 0.5F, 0.02F);
  EXPECT_NEAR(SampleNoiseDeviation(0.5F, 0.1F), 0.5F, 0.02F);
}

// Each component gets its own draw, not one shared offset.
TEST(SampleNoise, ActsOnEachComponent) {
  SampleNoise<Vec3>::Params params{0.5F};
  SampleNoise<Vec3>::State state;
  const Vec3 out = ApplyOnce<SampleNoise<Vec3>>(params, state, Vec3());
  EXPECT_NE(out.X(), out.Y());
  EXPECT_NE(out.Y(), out.Z());
}
