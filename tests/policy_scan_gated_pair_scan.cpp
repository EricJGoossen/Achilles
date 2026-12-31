// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::scan::GatedPairScan and PairGate: a pair pass's call for a
// lane group only when the group's gate word is nonzero.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/scan/gated_pair_scan.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::scan::GatedPairScan;
using achilles::policy::scan::PairGate;
using achilles::policy::scan::PairGateLike;
using achilles::policy::scan::PairStructure;

namespace {

// A field cursor holding one int word per group, as a LaneGroupIndexing
// field's cursor hands them out.
struct WordCursor {
  std::vector<int> words;
  template <typename T>
  T Load(size_t index) const {
    return static_cast<T>(words.at(index));
  }
};
static_assert(PairGateLike<PairGate<WordCursor, int>>);

}  // namespace

// Any nonzero word opens its group: a gate field is a set of bits, and which
// bits doesn't matter.
TEST(PairGateOpen, OpensWhereTheGroupsWordIsNonzero) {
  const PairGate<WordCursor, int> gate{WordCursor{{0, 3, 0, -1}}};
  EXPECT_FALSE(gate.Open(0));
  EXPECT_TRUE(gate.Open(1));
  EXPECT_FALSE(gate.Open(2));
  EXPECT_TRUE(gate.Open(3));
}

// An open group is handed exactly what PairScan hands it, and a closed one
// isn't visited at all.
TEST(GatedPairScan, CallsOnlyForAnOpenGroup) {
  constexpr std::size_t kNone = PairTopology::kNoPartner;
  const std::array<std::size_t, 8> sources = {0, 0, 0, 0, 0, 0, 0, 0};
  const std::array<std::size_t, 8> partners = {4, 5, 6, 7, 5, kNone, 7, kNone};
  const PairTopology pairs(JointTopology(sources, 4), partners);
  const PairGate<WordCursor, int> gate{WordCursor{{0, 1}}};
  std::vector<std::size_t> groups;
  std::uint64_t seen_lanes = 0;
  const auto record = [&](std::size_t group,
                          BroadcastIndex /*source*/,
                          std::size_t /*partner_group*/,
                          PairStructure structure) {
    groups.push_back(group);
    seen_lanes = structure.distinct_lanes;
  };
  GatedPairScan::Visit<4>(record, pairs, 0, BroadcastIndex{0}, gate);
  GatedPairScan::Visit<4>(record, pairs, 1, BroadcastIndex{0}, gate);
  EXPECT_EQ(groups, std::vector<std::size_t>{1});
  EXPECT_EQ(seen_lanes, 0b0101U);
}
