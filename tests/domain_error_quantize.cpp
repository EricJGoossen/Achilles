// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::Quantize: values rounded to a resolution's steps.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/quantize.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::Quantize;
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

// Values round to the nearest step, not down.
TEST(Quantize, RoundsToTheNearestStep) {
  Quantize<float>::Params params{0.25F};
  Quantize<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<Quantize<float>>(params, state, 1.1F), 1.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Quantize<float>>(params, state, 1.2F), 1.25F);
}
