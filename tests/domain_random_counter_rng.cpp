// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/domain/random/counter_rng.hpp.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/random/counter_rng.hpp"

using achilles::domain::random::CounterRng;

namespace {

constexpr int kSamples = 20000;

}  // namespace

// Draws depend only on stream and counter: what makes runs repeat.
TEST(CounterRng, SameStreamAndCounterGiveTheSameDraws) {
  CounterRng a(7, 42);
  CounterRng b(7, 42);
  for (int i = 0; i < 16; ++i) {
    EXPECT_EQ(a.Bits(), b.Bits());
  }
}

// Two instances, or two ticks, never share noise.
TEST(CounterRng, ADifferentStreamOrCounterGivesDifferentDraws) {
  CounterRng base(7, 42);
  CounterRng other_stream(8, 42);
  CounterRng other_counter(7, 43);
  const std::uint64_t first = base.Bits();
  EXPECT_NE(first, other_stream.Bits());
  EXPECT_NE(first, other_counter.Bits());
}

// Each draw from one generator is new.
TEST(CounterRng, SuccessiveDrawsDiffer) {
  CounterRng rng(1, 1);
  const std::uint64_t first = rng.Bits();
  EXPECT_NE(first, rng.Bits());
}

// Uniform draws stay in [0, 1) and average a half.
TEST(CounterRng, UniformStaysInTheUnitIntervalWithMeanOneHalf) {
  double sum = 0.0;
  for (int i = 0; i < kSamples; ++i) {
    CounterRng rng(3, static_cast<std::uint64_t>(i));
    const float u = rng.Uniform();
    ASSERT_GE(u, 0.0F);
    ASSERT_LT(u, 1.0F);
    sum += u;
  }
  EXPECT_NEAR(sum / kSamples, 0.5, 0.01);
}

// Normal draws are standard: zero mean, unit variance, always finite.
TEST(CounterRng, NormalHasZeroMeanAndUnitVariance) {
  double sum = 0.0;
  double sum_squares = 0.0;
  for (int i = 0; i < kSamples; ++i) {
    CounterRng rng(5, static_cast<std::uint64_t>(i));
    const double x = rng.Normal();
    ASSERT_TRUE(std::isfinite(x));
    sum += x;
    sum_squares += x * x;
  }
  const double mean = sum / kSamples;
  EXPECT_NEAR(mean, 0.0, 0.03);
  EXPECT_NEAR((sum_squares / kSamples) - (mean * mean), 1.0, 0.04);
}
