// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::Saturate: each component clamped to a range.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/effect_contract.hpp"
#include "domain/error/saturate.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::Saturate;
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

}  // namespace

// Each component clamps on its own, either sign; zero means no limit.
TEST(Saturate, ClampsEachComponentToTheLimitAndZeroIsUnlimited) {
  Saturate<Vec3>::Params params{1.0F};
  Saturate<Vec3>::State state;
  const Vec3 out =
      ApplyOnce<Saturate<Vec3>>(params, state, Vec3(2.0F, -3.0F, 0.5F));
  EXPECT_FLOAT_EQ(out.X(), 1.0F);
  EXPECT_FLOAT_EQ(out.Y(), -1.0F);
  EXPECT_FLOAT_EQ(out.Z(), 0.5F);

  Saturate<float>::Params unlimited{0.0F};
  Saturate<float>::State unlimited_state;
  EXPECT_FLOAT_EQ(
      ApplyOnce<Saturate<float>>(unlimited, unlimited_state, 100.0F), 100.0F
  );
}
