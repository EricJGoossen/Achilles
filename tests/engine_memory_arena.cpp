// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/engine/memory/arena.hpp.
#include <gtest/gtest.h>

#include <bit>
#include <cstddef>
#include <cstdint>

#include "engine/memory/arena.hpp"

using achilles::engine::memory::Arena;

// A fresh arena is empty, with the size and alignment it was given.
TEST(ArenaConstruction, AccessorsMatchArguments) {
  Arena arena(128, 16);

  EXPECT_EQ(arena.Used(), 0U);
  EXPECT_EQ(arena.Capacity(), 128U);
  EXPECT_EQ(arena.BaseAlignment(), 16U);
}

// Aligned requests take exactly their bytes: SimAllocator's exact budget.
TEST(ArenaAllocate, BumpsCursorByExactlyTheRequestedBytes) {
  Arena arena(128, 16);

  arena.Allocate(16, 16);
  EXPECT_EQ(arena.Used(), 16U);
  arena.Allocate(8, 8);
  EXPECT_EQ(arena.Used(), 24U);
}

// A second allocation whose alignment doesn't already divide the current
// cursor must round the cursor up first -- the returned pointer, not just
// Used(), is what a caller actually dereferences, so this checks the
// pointer's own alignment, not just the bookkeeping.
TEST(ArenaAllocate, RoundsCursorUpToRequestedAlignment) {
  Arena arena(128, 32);

  std::byte* first = arena.Allocate(3, 1);   // cursor now at 3, unaligned
  std::byte* second = arena.Allocate(8, 8);  // must round 3 up to 8

  EXPECT_EQ(second - first, 8);
  EXPECT_EQ(std::bit_cast<std::uintptr_t>(second) % 8, 0U);
}

// Two blocks never share a byte.
TEST(ArenaAllocate, SequentialAllocationsNeverOverlap) {
  Arena arena(64, 16);

  std::byte* first = arena.Allocate(10, 1);
  std::byte* second = arena.Allocate(10, 1);

  EXPECT_GE(second, first + 10);
}

// Every byte of a carved block is zeroed, not just the first.
TEST(ArenaZeroFill, WritesZeroToEveryByteOfTheGivenBlock) {
  Arena arena(16, 8);
  std::byte* block = arena.Allocate(16, 8);
  for (std::size_t i = 0; i < 16; ++i) {
    block[i] = std::byte{0xFF};
  }

  arena.ZeroFill(block, 16);

  for (std::size_t i = 0; i < 16; ++i) {
    EXPECT_EQ(block[i], std::byte{0});
  }
}

// A block can't be more aligned than the arena's own base.
TEST(ArenaAllocatePrecondition, DiesWhenAlignmentExceedsBaseAlignment) {
  Arena arena(128, 8);

  EXPECT_DEATH(
      arena.Allocate(16, 16), "not constructed with enough base alignment"
  );
}

// Alignment must be a power of two to round up to.
TEST(ArenaAllocatePrecondition, DiesOnNonPowerOfTwoAlignment) {
  Arena arena(128, 16);

  // 3 <= base_alignment (16), so this isolates the power-of-two check from
  // the base-alignment check above rather than tripping both.
  EXPECT_DEATH(arena.Allocate(8, 3), "power of two");
}

// An empty block is a caller bug; SimAllocator skips them.
TEST(ArenaAllocatePrecondition, DiesOnZeroBytes) {
  Arena arena(128, 16);

  EXPECT_DEATH(arena.Allocate(0, 8), "bytes must be > 0");
}

// The arena never grows: overrunning it is a budget bug.
TEST(ArenaAllocatePrecondition, DiesOnOverflow) {
  Arena arena(8, 8);

  EXPECT_DEATH(arena.Allocate(16, 8), "Arena overflow");
}
