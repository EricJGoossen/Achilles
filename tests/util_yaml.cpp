// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::TryParseNumber: a YAML value read as a number, or a plain no
// for anything else -- never a throw a loader would have to catch.
#include <gtest/gtest.h>
#include <yaml-cpp/node/parse.h>

#include "util/yaml.hpp"

using achilles::util::TryParseNumber;

// A number parses into `out`.
TEST(TryParseNumber, ParsesANumber) {
  float out = 0.0F;
  EXPECT_TRUE(TryParseNumber(YAML::Load("2.5"), out));
  EXPECT_FLOAT_EQ(out, 2.5F);
  double precise = 0.0;
  EXPECT_TRUE(TryParseNumber(YAML::Load("-1e-3"), precise));
  EXPECT_DOUBLE_EQ(precise, -1e-3);
}

// Text, a sequence or a missing key is a no, and `out` keeps its value.
TEST(TryParseNumber, RefusesAnythingElseLeavingOutAlone) {
  float out = 7.0F;
  EXPECT_FALSE(TryParseNumber(YAML::Load("fast"), out));
  EXPECT_FALSE(TryParseNumber(YAML::Load("[1, 2]"), out));
  EXPECT_FALSE(TryParseNumber(YAML::Load("{a: 1}")["missing"], out));
  EXPECT_FLOAT_EQ(out, 7.0F);
}
