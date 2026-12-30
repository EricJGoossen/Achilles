// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::GaussianNoise: white noise given as a density, so
// its per-sample sigma scales with the rate.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/gaussian_noise.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::GaussianNoise;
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

}  // namespace

// No noise density adds nothing.
TEST(GaussianNoise, ZeroDensityIsIdentity) {
  GaussianNoise<float>::Params params{0.0F};
  GaussianNoise<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<GaussianNoise<float>>(params, state, 3.0F), 3.0F);
}

// A density's per-sample spread grows as the rate does, as datasheets mean.
TEST(GaussianNoise, PerSampleSigmaIsDensityOverRootDt) {
  constexpr int kSamples = 20000;
  constexpr float kDensity = 0.02F;
  GaussianNoise<float>::Params params{kDensity};
  GaussianNoise<float>::State state;
  double sum_squares = 0.0;
  for (int i = 0; i < kSamples; ++i) {
    const float out = ApplyOnce<GaussianNoise<float>>(
        params, state, 0.0F, static_cast<std::uint64_t>(i)
    );
    sum_squares += static_cast<double>(out) * out;
  }
  const double sigma = std::sqrt(sum_squares / kSamples);
  EXPECT_NEAR(sigma / (kDensity / std::sqrt(kDt)), 1.0, 0.03);
}
