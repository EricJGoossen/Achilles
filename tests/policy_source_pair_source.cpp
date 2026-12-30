// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::source::PairSource: a pair pass's one source row per lane
// group, broadcast to every lane.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/source/pair_source.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::source::PairSource;

// A group's source is its first lane's source row, as a broadcast: every
// lane of a pair group shares one source body.
TEST(PairSource, IsTheGroupsSourceRowBroadcast) {
  const std::array<std::size_t, 8> sources = {3, 3, 3, 3, 6, 6, 6, 6};
  const std::array<std::size_t, 8> partners = {4, 5, 6, 7, 7, 8, 9, 10};
  const PairTopology pairs(JointTopology(sources, 4), partners);
  EXPECT_EQ((PairSource::Of<4>(pairs, 0).row), 3U);
  EXPECT_EQ((PairSource::Of<4>(pairs, 1).row), 6U);
  EXPECT_TRUE(PairSource::kBatchable);
}
