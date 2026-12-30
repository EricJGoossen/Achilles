// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::memory::BufferedScalar: an actuator's handle on its one
// element of a double-buffered field, always adding into the write half.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>

#include "engine/memory/buffered_scalar.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"

using achilles::engine::memory::BufferedScalar;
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

// Add accumulates into the write half and nowhere else -- not the read half
// the tick in progress is using.
TEST(BufferedScalar, AddAccumulatesIntoTheWriteHalfOnly) {
  Region region = {7.0F, 7.0F};
  BufferParity parity{0};
  BufferedScalar<float> slot(Bytes(region), kBlockBytes, &parity);
  slot.Add(1.5F);
  slot.Add(2.0F);
  EXPECT_FLOAT_EQ(region[0], 7.0F);
  EXPECT_FLOAT_EQ(region[1], 10.5F);
}

// A handle is made once and kept (an actuator lives across many ticks), so
// it must follow the parity each time it writes rather than caching a half.
TEST(BufferedScalar, FollowsAParityFlipWithoutBeingRebuilt) {
  Region region = {0.0F, 0.0F};
  BufferParity parity{0};
  BufferedScalar<float> slot(Bytes(region), kBlockBytes, &parity);
  slot.Add(1.0F);
  parity.value = 1;
  slot.Add(2.0F);
  EXPECT_FLOAT_EQ(region[0], 2.0F);
  EXPECT_FLOAT_EQ(region[1], 1.0F);
}
