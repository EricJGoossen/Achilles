// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::buffering::DoubleBuffering on raw memory: the two halves'
// offsets every double-buffered View read is built on. Exercised directly, not
// through a SimAllocator, so a wrong offset fails here by name rather than as
// a stale value several layers up.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>

#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"

using achilles::policy::buffering::BufferParity;
using achilles::policy::buffering::BufferSide;
using achilles::policy::buffering::DoubleBuffering;

namespace {

struct Group;
using Reader = DoubleBuffering<Group, BufferSide::kRead>;
using Writer = DoubleBuffering<Group, BufferSide::kWrite>;

// One float per block, so a region of DoubleBuffering's kBlockCount floats
// is [half 0 | half 1] and each half's value is directly addressable.
constexpr std::size_t kBlockBytes = sizeof(float);
using Region = std::array<float, Reader::kBlockCount>;

std::byte* Bytes(Region& region) {
  return std::bit_cast<std::byte*>(region.data());
}

}  // namespace

// The read side addresses half `parity` and the write side the other one --
// if the two offsets ever coincided, an actuator would scribble on the tick
// in progress.
TEST(DoubleBuffering, ReadAndWriteSidesAreTheTwoHalvesForEitherParity) {
  BufferParity even{0};
  BufferParity odd{1};
  EXPECT_EQ(Reader::ReadOffset(&even, kBlockBytes), 0 * kBlockBytes);
  EXPECT_EQ(Writer::ReadOffset(&even, kBlockBytes), 1 * kBlockBytes);
  EXPECT_EQ(Reader::ReadOffset(&odd, kBlockBytes), 1 * kBlockBytes);
  EXPECT_EQ(Writer::ReadOffset(&odd, kBlockBytes), 0 * kBlockBytes);
}

// Both halves must start as the populated first half, so the first tick
// reads archetype data whichever half it starts on.
TEST(DoubleBuffering, ReplicateCopiesTheFirstHalfIntoTheSecond) {
  Region region = {7.0F, 0.0F};
  Reader::Replicate(Bytes(region), kBlockBytes);
  EXPECT_FLOAT_EQ(region[0], 7.0F);
  EXPECT_FLOAT_EQ(region[1], 7.0F);
}

// Proves ReadOffset's precondition fires: a View over a double-buffered
// field built without its group's parity would otherwise read garbage.
TEST(DoubleBuffering, DiesReadingWithoutAParity) {
  EXPECT_DEATH(
      (void)Reader::ReadOffset(nullptr, kBlockBytes),
      "a View over a double-buffered field"
  );
}
