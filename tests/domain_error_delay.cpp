// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::Delay: values reported a fixed number of samples
// late.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/delay.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::Delay;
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

// Late by N samples, holding the oldest until N have been seen.
TEST(Delay, ReportsTheValueFromThatManySamplesAgo) {
  Delay<float>::Params params{2};
  Delay<float>::State state;
  // Until two samples have been taken, the oldest one it has.
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 1.0F), 1.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 2.0F), 1.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 3.0F), 1.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 4.0F), 2.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 5.0F), 3.0F);
}

// No delay reports each sample as it comes.
TEST(Delay, ZeroSamplesIsIdentity) {
  Delay<float>::Params params{0};
  Delay<float>::State state;
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 1.0F), 1.0F);
  EXPECT_FLOAT_EQ(ApplyOnce<Delay<float>>(params, state, 2.0F), 2.0F);
}
