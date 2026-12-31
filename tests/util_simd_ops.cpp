// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::SimdAccumulate: the lane reduction every BroadcastIndex
// output (policy/indexing/base_indexing.hpp) bottoms out in, one leaf at a time
// (Assembler::Accumulate, engine/assembly/assembler.hpp).
#include <gtest/gtest.h>

// Emulated batches give this file the 4-, 8- and 32-lane widths testing.md
// 9.4 asks for regardless of the build's native SIMD target: tests/
// CMakeLists.txt switches them on for this target.

#include <array>
#include <cstddef>
#include <cstdint>
#include <xsimd/xsimd.hpp>

#include "util/simd_ops.hpp"

using achilles::util::SimdAccumulate;

namespace {

template <std::size_t Bits>
using EmulatedBatch = xsimd::batch<float, xsimd::emulated<Bits>>;

// 1, 2, ..., N in lanes 0 .. N-1, so the expected sum N (N + 1) / 2 can only
// come out if every lane was folded in exactly once.
template <typename Batch>
Batch Ascending() {
  std::array<float, Batch::size> lanes{};
  for (std::size_t i = 0; i < Batch::size; ++i) {
    lanes[i] = static_cast<float>(i + 1);
  }
  return Batch::load_unaligned(lanes.data());
}

template <typename Batch>
float AscendingSum() {
  constexpr auto kN = static_cast<float>(Batch::size);
  return kN * (kN + 1.0F) * 0.5F;
}

}  // namespace

namespace {

// ArithmeticLike and StorageLike are closed sets of types, so each one's
// archetype is its smallest member.
using ArithmeticArchetype = float;
static_assert(achilles::util::ArithmeticLike<ArithmeticArchetype>);
static_assert(achilles::util::ArithmeticLike<EmulatedBatch<128>>);
static_assert(!achilles::util::ArithmeticLike<float*>);

using StorageArchetype = std::uint8_t;
static_assert(achilles::util::StorageLike<StorageArchetype>);
static_assert(!achilles::util::StorageLike<float>);

}  // namespace

// A scalar value is its own one-lane sum: ptr[0] += val, nothing more.
TEST(SimdAccumulate, ScalarAddsOntoTheStoredValue) {
  float stored = 10.0F;
  SimdAccumulate(&stored, 2.5F);
  EXPECT_FLOAT_EQ(stored, 12.5F);
}

// The stored value survives: += onto it, never = (testing.md 9.2) -- a
// reduction landing on a row an earlier pass already reduced into must add
// on top of it.
TEST(SimdAccumulate, BatchAddsItsLaneSumOntoTheStoredValue) {
  using Batch = xsimd::batch<float>;
  float stored = 100.0F;
  SimdAccumulate(&stored, Ascending<Batch>());
  EXPECT_FLOAT_EQ(stored, 100.0F + AscendingSum<Batch>());
}

// Every lane counts once, at each width -- a reduction that dropped or
// doubled a lane past the native width would only show up here.
TEST(SimdAccumulate, FoldsEveryLaneAtFourLanes) {
  using Batch = EmulatedBatch<128>;
  static_assert(Batch::size == 4);
  float stored = 0.0F;
  SimdAccumulate(&stored, Ascending<Batch>());
  EXPECT_FLOAT_EQ(stored, AscendingSum<Batch>());
}

// Every lane is summed in at 8 lanes (testing.md 9.4).
TEST(SimdAccumulate, FoldsEveryLaneAtEightLanes) {
  using Batch = EmulatedBatch<256>;
  static_assert(Batch::size == 8);
  float stored = 0.0F;
  SimdAccumulate(&stored, Ascending<Batch>());
  EXPECT_FLOAT_EQ(stored, AscendingSum<Batch>());
}

// Every lane is summed in at 32 lanes (testing.md 9.4).
TEST(SimdAccumulate, FoldsEveryLaneAtThirtyTwoLanes) {
  using Batch = EmulatedBatch<1024>;
  static_assert(Batch::size == 32);
  float stored = 0.0F;
  SimdAccumulate(&stored, Ascending<Batch>());
  EXPECT_FLOAT_EQ(stored, AscendingSum<Batch>());
}

// Only the one element at ptr is touched -- a reduction into one row must
// never spill into the next.
TEST(SimdAccumulate, TouchesOnlyTheFirstElement) {
  std::array<float, 3> stored = {1.0F, 2.0F, 3.0F};
  SimdAccumulate(stored.data(), Ascending<EmulatedBatch<256>>());
  EXPECT_FLOAT_EQ(stored[0], 1.0F + AscendingSum<EmulatedBatch<256>>());
  EXPECT_FLOAT_EQ(stored[1], 2.0F);
  EXPECT_FLOAT_EQ(stored[2], 3.0F);
}

// SimdAccumulate's lane mask: only the named lanes fold in, so a reduction
// can leave out a group's padding lanes.
TEST(SimdAccumulate, FoldsInOnlyTheNamedLanes) {
  using B = xsimd::batch<float>;
  std::array<float, B::size> lanes{};
  for (std::size_t i = 0; i < B::size; ++i) {
    lanes[i] = static_cast<float>(i + 1);
  }
  float sum = 10.0F;
  achilles::util::SimdAccumulate(&sum, B::load_unaligned(lanes.data()), 0b101U);
  EXPECT_FLOAT_EQ(sum, 10.0F + 1.0F + 3.0F);
}
