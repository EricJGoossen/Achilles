// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::math::Scalar: one value as a domain type, so an op's
// whole-sim and per-row scalars go through the same assemblers as vectors.
#include <gtest/gtest.h>

#include <xsimd/xsimd.hpp>

#include "domain/math/scalar.hpp"

using achilles::domain::math::Scalar;

// Arithmetic and compound assignment act on the one value.
TEST(Scalar, ArithmeticActsOnTheValue) {
  Scalar<float> a(6.0F);
  const Scalar<float> b(2.0F);
  EXPECT_FLOAT_EQ((a + b).Value(), 8.0F);
  EXPECT_FLOAT_EQ((a - b).Value(), 4.0F);
  EXPECT_FLOAT_EQ((a * b).Value(), 12.0F);
  EXPECT_FLOAT_EQ((a / b).Value(), 3.0F);
  EXPECT_FLOAT_EQ((-a).Value(), -6.0F);
  a += b;
  a *= b;
  a -= b;
  a /= b;
  EXPECT_FLOAT_EQ(a.Value(), 7.0F);
}

// Comparisons give the value type's mask: a lane mask for a batch.
TEST(Scalar, ComparesAndGivesTheValueTypesMask) {
  const Scalar<float> a(1.0F);
  const Scalar<float> b(2.0F);
  EXPECT_TRUE(a < b);
  EXPECT_TRUE(a <= b);
  EXPECT_FALSE(a > b);
  EXPECT_FALSE(a >= b);
  EXPECT_TRUE(a != b);
  EXPECT_FALSE(a == b);
  using Batch = xsimd::batch<float>;
  const auto lanes = Scalar<Batch>(Batch(1.0F)) < Scalar<Batch>(Batch(2.0F));
  EXPECT_TRUE(xsimd::all(lanes));
}

// Zero, the padding seed and the tuple an assembler flattens it to.
TEST(Scalar, ZeroPaddingAndTuple) {
  EXPECT_FLOAT_EQ(Scalar<float>::Zero().Value(), 0.0F);
  EXPECT_FLOAT_EQ(Scalar<float>::PaddingSeed().Value(), 0.0F);
  Scalar<float> s(3.0F);
  EXPECT_FLOAT_EQ(s.SetZero().Value(), 0.0F);
  EXPECT_FLOAT_EQ(std::get<0>(Scalar<float>(4.0F).ToTuple()), 4.0F);
}
