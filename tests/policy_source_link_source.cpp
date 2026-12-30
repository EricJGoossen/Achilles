// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::source::LinkSource: an attachment row's mount joint.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "domain/topology/joint_topology.hpp"
#include "policy/source/link_source.hpp"

using achilles::domain::topology::JointTopology;
using achilles::policy::source::LinkSource;

// A row's source is the joint row it's linked to, and it runs a row at a
// time: attachments of one kind can sit on any joints, not one lane group.
TEST(LinkSource, IsTheRowsLinkedJoint) {
  const std::array<std::size_t, 3> links = {7, 2, 7};
  const JointTopology topology(links, 1);
  EXPECT_EQ((LinkSource::Of<1>(topology, 0)), 7U);
  EXPECT_EQ((LinkSource::Of<1>(topology, 1)), 2U);
  EXPECT_FALSE(LinkSource::kBatchable);
}
