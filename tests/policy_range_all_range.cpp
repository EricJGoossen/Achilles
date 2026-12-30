// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::range::AllRange: every group of a pass's rows, whether the
// rows come as a count or as a topology.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "policy/range/all_range.hpp"

using achilles::domain::topology::JointTopology;
using achilles::policy::range::AllRange;

// Always from group 0: a pass over every row never skips a leading one.
TEST(AllRange, BeginsAtTheFirstGroup) {
  EXPECT_EQ((AllRange::Begin<1>(std::size_t{12})), 0U);
  EXPECT_EQ((AllRange::Begin<4>(std::size_t{12})), 0U);
}

// A row count ends at count / Stride groups: the overload a linear pass's
// view.Size() reaches.
TEST(AllRange, EndsAtTheRowCountInGroups) {
  EXPECT_EQ((AllRange::End<1>(std::size_t{12})), 12U);
  EXPECT_EQ((AllRange::End<4>(std::size_t{12})), 3U);
  EXPECT_EQ((AllRange::End<4>(std::size_t{0})), 0U);
}

// A topology ends at its Size() in groups: the overload a tree or pair pass
// reaches. Both overloads must agree on the same row count.
TEST(AllRange, EndsAtATopologysSizeInGroups) {
  const std::array<std::size_t, 8> parents = {8, 8, 8, 8, 0, 1, 2, 3};
  const JointTopology topology(parents, 4);
  EXPECT_EQ((AllRange::End<4>(topology)), 2U);
  EXPECT_EQ((AllRange::End<1>(topology)), 8U);
}
