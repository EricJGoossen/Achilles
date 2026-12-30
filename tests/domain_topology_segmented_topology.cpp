// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::topology::SegmentedTopology: a list ordering's rows, cut
// into one segment per kind.
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <vector>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/segmented_topology.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::SegmentedTopology;

// Each kind's segment begins and ends where the table says.
TEST(SegmentedTopology, ReportsEachSegmentsRows) {
  const std::vector<size_t> parents = {9, 9, 9, 9, 9};
  const std::vector<size_t> segments = {0, 2, 5};
  const achilles::domain::topology::SegmentedTopology topology(
      achilles::domain::topology::JointTopology(parents, 1), segments
  );
  ASSERT_EQ(topology.SegmentCount(), 2U);
  EXPECT_EQ(topology.SegmentBegin(0), 0U);
  EXPECT_EQ(topology.SegmentEnd(0), 2U);
  EXPECT_EQ(topology.SegmentBegin(1), 2U);
  EXPECT_EQ(topology.SegmentEnd(1), 5U);
}

// An ordering with no lists has no segments.
TEST(SegmentedTopology, NoSegmentsIsZeroSegments) {
  const std::vector<size_t> parents;
  const achilles::domain::topology::SegmentedTopology topology(
      achilles::domain::topology::JointTopology(parents, 1), {}
  );
  EXPECT_EQ(topology.SegmentCount(), 0U);
}

// A segment past the last: a kind's pass asking for a segment its ordering
// doesn't have.
TEST(SegmentedTopology, DiesOnASegmentPastTheLast) {
  const std::vector<std::size_t> links = {0, 0};
  const std::vector<std::size_t> segments = {0, 2};
  const SegmentedTopology lists(JointTopology(links, 1), segments);
  EXPECT_DEATH((void)lists.SegmentBegin(1), "k < SegmentCount");
  EXPECT_DEATH((void)lists.SegmentEnd(1), "k < SegmentCount");
}
