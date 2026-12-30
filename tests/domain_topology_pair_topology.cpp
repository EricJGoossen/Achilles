// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::topology::PairTopology: a pair ordering's rows, each with
// its source and its partner.
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <vector>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;

// Each pair row gives its source and partner, or no partner.
TEST(PairTopology, HoldsEachRowsSourceAndPartner) {
  using achilles::domain::topology::PairTopology;
  const std::vector<size_t> sources = {3, 3};
  const std::vector<size_t> partners = {4, PairTopology::kNoPartner};
  const PairTopology topology(
      achilles::domain::topology::JointTopology(sources, 2), partners
  );
  ASSERT_EQ(topology.Size(), 2U);
  EXPECT_EQ(topology[0], 3U);
  EXPECT_EQ(topology[1], 3U);
  EXPECT_EQ(topology.Partner(0), 4U);
  EXPECT_EQ(topology.Partner(1), PairTopology::kNoPartner);
}

// A partner asked of a row past the pairs: a pair pass reading off its end.
TEST(PairTopology, DiesOnARowPastThePairs) {
  const std::vector<std::size_t> sources = {0};
  const std::vector<std::size_t> partners = {1};
  const PairTopology pairs(JointTopology(sources, 1), partners);
  EXPECT_DEATH((void)pairs.Partner(1), "row < partners_.size");
}
