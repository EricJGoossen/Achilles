// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::indexing::GroupIndexing: one element per lane group, the
// index space of a pair pass's per-group words.
#include <gtest/gtest.h>

#include <cstddef>
#include <tuple>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/indexing/group_indexing.hpp"

using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::indexing::GroupIndexing;

// One element per whole lane group, whatever the lane width.
TEST(GroupIndexingCount, IsOnePerLaneGroup) {
  EXPECT_EQ(GroupIndexing<4>::Count(16), 4U);
  EXPECT_EQ(GroupIndexing<8>::Count(16), 2U);
  EXPECT_EQ(GroupIndexing<4>::Count(0), 0U);
}

// Each slot resolves to its own group index, read plainly.
TEST(GroupIndexingResolve, ResolvesToTheNamedSlotsGroupAsAScalar) {
  const auto indices =
      std::make_tuple(std::size_t{3}, BroadcastIndex{7}, std::size_t{5});
  EXPECT_EQ((GroupIndexing<4>::Resolve<0, 1>(indices, 16)), 3U);
  EXPECT_EQ((GroupIndexing<4>::Resolve<2, 1>(indices, 16)), 5U);
}

// A per-group word has no padding rows to seed.
TEST(GroupIndexingSeedPadding, WritesNothing) {
  const std::vector<size_t> offsets = {0, 0};
  const std::vector<size_t> sorted;
  const std::vector<achilles::domain::layout::JointRef> joints;
  const achilles::domain::layout::JointLayout layout(offsets, sorted, joints);
  int writes = 0;
  GroupIndexing<4>::SeedPadding(
      [&](std::size_t /*element*/) { ++writes; }, layout, 16
  );
  EXPECT_EQ(writes, 0);
}
