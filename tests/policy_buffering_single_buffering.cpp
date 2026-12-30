// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::buffering::SingleBuffering: one copy of a field, read in
// place.
#include <gtest/gtest.h>

#include <bit>
#include <cstddef>

#include "policy/buffering/single_buffering.hpp"

using achilles::policy::buffering::SingleBuffering;

namespace {

constexpr std::size_t kBlockBytes = sizeof(float);  // one float per block

}  // namespace

// A single-buffered field reads in place and must never dereference the
// parity -- a View with no double-buffered field is allowed to hold null.
TEST(SingleBuffering, ReadsInPlaceWithoutTouchingTheParity) {
  EXPECT_EQ(SingleBuffering::kBlockCount, 1U);
  EXPECT_EQ(SingleBuffering::ReadOffset(nullptr, kBlockBytes), 0U);
}

// One copy has nothing to replicate: Replicate leaves the block as it was.
TEST(SingleBuffering, ReplicateLeavesTheBlockAlone) {
  float value = 7.0F;
  SingleBuffering::Replicate(std::bit_cast<std::byte*>(&value), kBlockBytes);
  EXPECT_FLOAT_EQ(value, 7.0F);
}
