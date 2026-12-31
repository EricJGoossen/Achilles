// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::layout::BlockedLayout: PlanarLayout's leaves a lane group at
// a time, so a group's memory is its batched value.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>
#include <xsimd/xsimd.hpp>

#include "algorithms/sim_types.hpp"
#include "domain/math/vector3.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/blocked_layout.hpp"

using achilles::domain::math::Vector3;
using achilles::policy::layout::BlockedLayout;
using achilles::policy::layout::LayoutPolicyLike;
using achilles::policy::layout::NoRowTable;

static_assert(LayoutPolicyLike<BlockedLayout>);

namespace {

using V3A = achilles::algorithms::Vector3Assembler<float>;
constexpr std::size_t kL = xsimd::batch<float>::size;

}  // namespace

// One instance's leaves are a lane group's run apart, and a block holds
// every leaf of every padded instance with nothing between.
TEST(BlockedLayoutSizes, LeafStrideIsOneLaneGroupAndBlocksArePacked) {
  EXPECT_EQ(BlockedLayout::StrideBytes<V3A>(4 * kL), kL * sizeof(float));
  EXPECT_EQ(BlockedLayout::BlockBytes<V3A>(4 * kL), 4 * kL * 3 * sizeof(float));
}

// Row r sits in lane group r / L, at lane r % L of that group's run.
TEST(BlockedLayoutRowOffset, PutsARowInItsLaneGroupsRunAtItsLane) {
  const std::size_t row = (2 * kL) + 3;
  EXPECT_EQ(
      (BlockedLayout::RowOffset<V3A, float>(row, NoRowTable{})),
      ((2 * kL * 3) + 3) * sizeof(float)
  );
}

// What makes in-place batches possible: rows written one scalar at a time
// read back as a lane group whose memory is exactly a Vector3 of batches,
// leaf after leaf.
TEST(BlockedLayoutMemory, ALaneGroupIsItsBatchedValueInMemory) {
  using B = xsimd::batch<float>;
  constexpr std::size_t kRows = 2 * kL;
  alignas(64) std::array<float, kRows * 3> block{};
  const std::size_t stride = BlockedLayout::StrideBytes<V3A>(kRows);
  auto* base = std::bit_cast<std::byte*>(block.data());
  for (std::size_t row = 0; row < kRows; ++row) {
    V3A::Write<float, BlockedLayout>(
        base + BlockedLayout::RowOffset<V3A, float>(row, NoRowTable{}),
        stride,
        Vector3<float>(
            static_cast<float>(row),
            10.0F + static_cast<float>(row),
            20.0F + static_cast<float>(row)
        )
    );
  }

  const auto* group1 = std::bit_cast<const Vector3<B>*>(
      base + BlockedLayout::RowOffset<V3A, float>(kL, NoRowTable{})
  );
  for (std::size_t lane = 0; lane < kL; ++lane) {
    EXPECT_FLOAT_EQ(group1->X().get(lane), static_cast<float>(kL + lane));
    EXPECT_FLOAT_EQ(
        group1->Z().get(lane), 20.0F + static_cast<float>(kL + lane)
    );
  }
}
