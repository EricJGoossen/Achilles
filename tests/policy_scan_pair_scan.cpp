// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::scan::PairScan: a pair pass's one call per lane group, with
// its partners' group and which lanes hold a real pair.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/scan/pair_scan.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::scan::PairScan;
using achilles::policy::scan::PairStructure;

namespace {

constexpr std::size_t kNone = PairTopology::kNoPartner;

}  // namespace

// Lanes with a partner set their bit, lanes without stay clear, and the
// partner group is the real partners' group: the overlap test ANDs exactly
// those bits in.
TEST(PairScan, MarksTheLanesWithAPartner) {
  const std::array<std::size_t, 8> sources = {0, 0, 0, 0, 0, 0, 0, 0};
  const std::array<std::size_t, 8> partners = {
      kNone, kNone, kNone, kNone, 5, kNone, 7, kNone
  };
  const PairTopology pairs(JointTopology(sources, 4), partners);
  std::size_t seen_group = 99;
  std::size_t seen_partner_group = 99;
  std::uint64_t seen_lanes = 0;
  PairScan::Visit<4>(
      [&](std::size_t group,
          BroadcastIndex /*source*/,
          std::size_t partner_group,
          PairStructure structure) {
        seen_group = group;
        seen_partner_group = partner_group;
        seen_lanes = structure.distinct_lanes;
      },
      pairs,
      1,
      BroadcastIndex{0}
  );
  EXPECT_EQ(seen_group, 1U);
  EXPECT_EQ(seen_partner_group, 1U);
  EXPECT_EQ(seen_lanes, 0b0101U);
}

// A group with no pair at all still calls once, with no lanes set: the op
// runs dense and masks everything off.
TEST(PairScan, AGroupWithNoPairCallsWithNoLanes) {
  const std::array<std::size_t, 4> sources = {0, 0, 0, 0};
  const std::array<std::size_t, 4> partners = {kNone, kNone, kNone, kNone};
  const PairTopology pairs(JointTopology(sources, 4), partners);
  int calls = 0;
  std::uint64_t seen_lanes = 1;
  PairScan::Visit<4>(
      [&](auto, auto, auto, PairStructure structure) {
        ++calls;
        seen_lanes = structure.distinct_lanes;
      },
      pairs,
      0,
      BroadcastIndex{0}
  );
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(seen_lanes, 0U);
}
