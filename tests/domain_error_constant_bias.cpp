// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::ConstantBias: a fixed offset added to every sample.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/constant_bias.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::ConstantBias;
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

// A bias offsets every sample by exactly itself.
TEST(ConstantBias, AddsTheBias) {
  ConstantBias<float>::Params params{0.25F};
  ConstantBias<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<ConstantBias<float>>(params, state, 1.0F), 1.25F);
}
