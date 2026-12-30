// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::error::ScaleError: a per-axis scale factor error, value *
// (1 + e).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "domain/error/effect_contract.hpp"
#include "domain/error/scale_error.hpp"
#include "domain/random/counter_rng.hpp"

using achilles::domain::error::ScaleError;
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

// Each axis scales by its own error, not a shared one.
TEST(ScaleError, MultipliesEachAxisByOnePlusItsError) {
  ScaleError<Vec3>::Params params{Vec3(0.1F, -0.2F, 0.0F)};
  ScaleError<Vec3>::State state;
  const Vec3 out =
      ApplyOnce<ScaleError<Vec3>>(params, state, Vec3(2.0F, 2.0F, 2.0F));
  EXPECT_FLOAT_EQ(out.X(), 2.2F);
  EXPECT_FLOAT_EQ(out.Y(), 1.6F);
  EXPECT_FLOAT_EQ(out.Z(), 2.0F);
}
