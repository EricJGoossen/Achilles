// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::traversal::PairTraversal: every lane group of a pair
// ordering, each source against a lane group of partners.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::scan::PairStructure;
using achilles::policy::traversal::Direction;
using achilles::policy::traversal::LinearTraversal;
using achilles::policy::traversal::PairTraversal;
using achilles::policy::traversal::TraversalLike;
using achilles::policy::traversal::TreeTraversal;

namespace {

// InitOp calls `op.Initialize(...)` by name (see TreeTraversal::InitOp/
// LinearTraversal::InitOp in policy/traversal/row_traversal.hpp) -- unlike
// Apply, which takes any two/one-argument callable, InitOp specifically
// requires an object with an Initialize method, so a bare lambda won't do here.
struct RecordingInitOp {
  size_t* seen;
  void Initialize(size_t base_index) const { *seen = base_index; }
};

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::scan::PairStructure;
using achilles::policy::traversal::PairTraversal;

struct PairCall {
  size_t group;
  size_t source;
  size_t partner_group;
  std::uint64_t lanes;
};

struct RecordingPairs {
  std::vector<PairCall>* calls;
  void operator()(
      size_t group,
      BroadcastIndex source,
      size_t partner_group,
      PairStructure structure
  ) const {
    calls->push_back(
        {group, source.row, partner_group, structure.distinct_lanes}
    );
  }
};

// Two lane groups of four pairs: source row 1 against body rows 4..7 (lane
// 2 padding), then source row 5 against body rows 8..11 (only lane 0).
struct TwoGroups {
  static constexpr size_t kNo = PairTopology::kNoPartner;
  std::vector<size_t> sources = {1, 1, 1, 1, 5, 5, 5, 5};
  std::vector<size_t> partners = {4, 5, kNo, 7, 8, kNo, kNo, kNo};
  PairTopology Topology() const {
    return {JointTopology(sources, 4), partners};
  }
};

}  // namespace

static_assert(
    TraversalLike<PairTraversal<Direction::kForward, 4>>,
    "PairTraversal must satisfy TraversalLike concept"
);

// Each group is handed its source, its partners' group and real lanes.
TEST(PairTraversalApply, VisitsEachLaneGroupWithItsSourcePartnersAndLanes) {
  TwoGroups pairs;
  std::vector<PairCall> calls;
  PairTraversal<Direction::kForward, 4>::Apply(
      RecordingPairs{&calls}, size_t{99}, pairs.Topology()
  );
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0].group, 0U);
  EXPECT_EQ(calls[0].source, 1U);
  EXPECT_EQ(calls[0].partner_group, 1U);
  EXPECT_EQ(calls[0].lanes, 0b1011U);
  EXPECT_EQ(calls[1].group, 1U);
  EXPECT_EQ(calls[1].source, 5U);
  EXPECT_EQ(calls[1].partner_group, 2U);
  EXPECT_EQ(calls[1].lanes, 0b0001U);
}

// Backward walks the same groups, last first (testing.md 9.2).
TEST(PairTraversalApply, BackwardVisitsTheGroupsInReverse) {
  TwoGroups pairs;
  std::vector<PairCall> calls;
  PairTraversal<Direction::kBackward, 4>::Apply(
      RecordingPairs{&calls}, size_t{99}, pairs.Topology()
  );
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0].group, 1U);
  EXPECT_EQ(calls[1].group, 0U);
}

// With no pairs there's nothing to visit (testing.md 9.2).
TEST(PairTraversalApply, NoPairsMakesNoCalls) {
  const std::vector<size_t> none;
  std::vector<PairCall> calls;
  PairTraversal<Direction::kForward, 4>::Apply(
      RecordingPairs{&calls},
      size_t{99},
      PairTopology(JointTopology(none, 4), none)
  );
  EXPECT_TRUE(calls.empty());
}

// A pass over pairs that reduces into a whole-sim value starts it from its
// Initialize, pairs or not -- passes over bodies may add to it after.
TEST(PairTraversalInitOp, InitializesEvenWithNoPairs) {
  const std::vector<size_t> none;
  size_t seen = 999;
  PairTraversal<Direction::kForward, 4>::InitOp(
      RecordingInitOp{&seen},
      size_t{99},
      PairTopology(JointTopology(none, 4), none)
  );
  EXPECT_EQ(seen, 0U);
}
