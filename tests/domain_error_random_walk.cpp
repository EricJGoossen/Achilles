// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::RandomWalk: a bias that starts where it's set and
// wanders as a random walk.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/random_walk.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::RandomWalk;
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

// The bias starts where set and only moves with an instability given.
TEST(RandomWalk, StartsAtItsInitialBiasAndThenWanders) {
  RandomWalk<float>::Params still{0.0F, 0.5F};
  RandomWalk<float>::State still_state;
  EXPECT_FLOAT_EQ(ApplyOnce<RandomWalk<float>>(still, still_state, 1.0F), 1.5F);

  RandomWalk<float>::Params walking{1.0F, 0.0F};
  RandomWalk<float>::State state;
  float last = 0.0F;
  bool moved = false;
  for (std::uint64_t tick = 0; tick < 10; ++tick) {
    const float out = ApplyOnce<RandomWalk<float>>(walking, state, 0.0F, tick);
    moved = moved || out != last;
    last = out;
  }
  EXPECT_TRUE(moved);
  EXPECT_FLOAT_EQ(last, state.bias);
}
