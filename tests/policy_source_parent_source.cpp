// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::source::ParentSource: a tree pass's parent group, and the
// base row a root's Initialize seeds.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "policy/source/parent_source.hpp"

using achilles::domain::topology::JointTopology;
using achilles::policy::source::ParentSource;

namespace {

// Two lane groups of 4: group 0's parents are the base row (8), group 1's
// are group 0's rows.
const std::array<std::size_t, 8> kParents = {8, 8, 8, 8, 0, 1, 2, 3};

}  // namespace

// A group's source is its first lane's parent, in groups: a batch-safe
// tree's lanes all share one parent group.
TEST(ParentSource, IsTheFirstLanesParentGroup) {
  const JointTopology parents(kParents, 4);
  EXPECT_EQ((ParentSource::Of<4>(parents, 1)), 0U);
  EXPECT_EQ((ParentSource::Of<4>(parents, 0)), 2U);  // the base row's group
}

// Unbatched, a row's source is its own parent row.
TEST(ParentSource, UnbatchedIsTheParentRow) {
  const JointTopology parents(kParents, 4);
  EXPECT_EQ((ParentSource::Of<1>(parents, 6)), 2U);
}

// The base row Initialize seeds is where row 0's parent points: the row
// every root reads.
TEST(ParentSource, InitRowIsTheRootsParent) {
  const JointTopology parents(kParents, 4);
  EXPECT_EQ((ParentSource::InitRow<1>(parents)), 8U);
  EXPECT_EQ((ParentSource::InitRow<4>(parents)), 2U);
}
