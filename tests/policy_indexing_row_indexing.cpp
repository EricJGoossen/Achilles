// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::indexing::RowIndexing: one element per row, the index space
// of every per-joint field.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <tuple>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/indexing/row_indexing.hpp"

using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::layout::kNoParent;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::indexing::RowIndexing;

// As many elements as rows, including none.
TEST(RowIndexingCount, IsTheRowCount) {
  EXPECT_EQ(RowIndexing::Count(0), 0U);
  EXPECT_EQ(RowIndexing::Count(16), 16U);
}

// Resolves to the named slot's index as the traversal handed it, scalar or
// broadcast alike: a row field reads exactly the row it's given.
TEST(RowIndexingResolve, PassesTheSlotsIndexThrough) {
  const auto indices = std::make_tuple(std::size_t{3}, BroadcastIndex{7});
  EXPECT_EQ((RowIndexing::Resolve<0, 4>(indices, 16)), 3U);
  EXPECT_EQ((RowIndexing::Resolve<1, 4>(indices, 16).row), 7U);
}

// Every padding row inside the layout, then every lane-rounding row past
// its base row, is seeded; real rows and the base row are never touched:
// the base row is a root's parent, seeded by Initialize instead.
TEST(RowIndexingSeedPadding, SeedsPaddingAndFillerButNotRealOrBaseRows) {
  // Rows 0 and 2 real, 1 padding; the base row is 3; rows 4 to 7 filler.
  const std::array<std::size_t, 2> offsets = {0, 2};
  const std::array<std::size_t, 2> sorted = {0, 2};
  const std::array<JointRef, 3> joints = {
      JointRef{0, 0}, JointRef{kNoParent, 0}, JointRef{0, 1}
  };
  const JointLayout layout(offsets, sorted, joints);
  std::vector<std::size_t> written;
  RowIndexing::SeedPadding(
      [&](std::size_t element) { written.push_back(element); }, layout, 8
  );
  EXPECT_EQ(written, (std::vector<std::size_t>{1, 4, 5, 6, 7}));
}
