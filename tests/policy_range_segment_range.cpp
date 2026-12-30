// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::range::SegmentRange: one segment of a list ordering's rows,
// the range a kind's own pass walks.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "policy/range/segment_range.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::SegmentedTopology;
using achilles::policy::range::SegmentRange;

namespace {

// Three segments: rows [0, 2), [2, 2) (empty), [2, 5).
const std::array<std::size_t, 5> kLinks = {0, 0, 1, 1, 1};
const std::array<std::size_t, 4> kSegments = {0, 2, 2, 5};

SegmentedTopology Lists() { return {JointTopology(kLinks, 1), kSegments}; }

}  // namespace

// Each K walks exactly its own segment's rows: a kind's pass mustn't read
// a neighbor's records.
TEST(SegmentRange, WalksExactlyItsOwnSegment) {
  const SegmentedTopology lists = Lists();
  EXPECT_EQ((SegmentRange<0>::Begin<1>(lists)), 0U);
  EXPECT_EQ((SegmentRange<0>::End<1>(lists)), 2U);
  EXPECT_EQ((SegmentRange<2>::Begin<1>(lists)), 2U);
  EXPECT_EQ((SegmentRange<2>::End<1>(lists)), 5U);
}

// A kind with no instances walks nothing (testing.md 9.2: zero length).
TEST(SegmentRange, AnEmptySegmentWalksNothing) {
  const SegmentedTopology lists = Lists();
  EXPECT_EQ(
      (SegmentRange<1>::Begin<1>(lists)), (SegmentRange<1>::End<1>(lists))
  );
}
