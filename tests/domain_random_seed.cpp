// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::random::GenerateSeed: a fresh seed for a run given none.
#include <gtest/gtest.h>

#include <cstdint>
#include <set>

#include "domain/random/seed.hpp"

using achilles::domain::random::GenerateSeed;

// Fresh each call: two runs given no seed must not share their noise. A
// 64-bit collision among a few draws would be astronomically unlikely, so any
// repeat means the source isn't random.
TEST(GenerateSeed, DrawsADifferentSeedEachCall) {
  std::set<std::uint64_t> seeds;
  for (int i = 0; i < 8; ++i) {
    seeds.insert(GenerateSeed());
  }
  EXPECT_EQ(seeds.size(), 8U);
}
