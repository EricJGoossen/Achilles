// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::traversal::GatedPairTraversal: PairTraversal over only the
// lane groups a gate opens.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/scan/gated_pair_scan.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/gated_pair_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"

using achilles::domain::topology::JointTopology;
using achilles::domain::topology::PairTopology;
using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::scan::PairGateLike;
using achilles::policy::scan::PairStructure;
using achilles::policy::traversal::Direction;
using achilles::policy::traversal::GatedPairTraversal;
using achilles::policy::traversal::PairTraversal;
using achilles::policy::traversal::TraversalLike;

namespace {

// InitOp calls `op.Initialize(...)` by name (see TreeTraversal::InitOp/
// LinearTraversal::InitOp in policy/traversal/row_traversal.hpp) -- unlike
// Apply, which takes any two/one-argument callable, InitOp specifically
// requires an object with an Initialize method, so a bare lambda won't do here.
struct RecordingInitOp {
  size_t* seen;
  void Initialize(size_t base_index) const { *seen = base_index; }
};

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

// The least a gate can be: PairGateLike's archetype.
struct PairGateArchetype {
  bool open = true;
  bool Open(size_t /*group*/) const { return open; }
};
static_assert(PairGateLike<PairGateArchetype>);

// Opens exactly the groups listed.
struct ListGate {
  std::vector<bool> open;
  bool Open(size_t group) const { return open.at(group); }
};
static_assert(PairGateLike<ListGate>);

}  // namespace

static_assert(
    TraversalLike<GatedPairTraversal<Direction::kForward, 4>>,
    "GatedPairTraversal must satisfy TraversalLike concept"
);

// A closed group is skipped, and an open one is handed what PairTraversal
// would hand it.
TEST(GatedPairTraversalApply, VisitsOnlyTheGroupsTheGateOpens) {
  TwoGroups pairs;
  std::vector<PairCall> calls;
  GatedPairTraversal<Direction::kForward, 4>::Apply(
      RecordingPairs{&calls},
      size_t{99},
      pairs.Topology(),
      ListGate{{false, true}}
  );
  ASSERT_EQ(calls.size(), 1U);
  EXPECT_EQ(calls[0].group, 1U);
  EXPECT_EQ(calls[0].source, 5U);
  EXPECT_EQ(calls[0].partner_group, 2U);
  EXPECT_EQ(calls[0].lanes, 0b0001U);
}

// Gating only ever takes groups away: with none closed it is PairTraversal,
// here walking backward.
TEST(GatedPairTraversalApply, AnOpenGateVisitsAsPairTraversalDoes) {
  TwoGroups pairs;
  std::vector<PairCall> gated;
  std::vector<PairCall> plain;
  GatedPairTraversal<Direction::kBackward, 4>::Apply(
      RecordingPairs{&gated}, size_t{99}, pairs.Topology(), PairGateArchetype{}
  );
  PairTraversal<Direction::kBackward, 4>::Apply(
      RecordingPairs{&plain}, size_t{99}, pairs.Topology()
  );
  ASSERT_EQ(gated.size(), plain.size());
  for (size_t i = 0; i < plain.size(); ++i) {
    EXPECT_EQ(gated[i].group, plain[i].group);
    EXPECT_EQ(gated[i].source, plain[i].source);
    EXPECT_EQ(gated[i].partner_group, plain[i].partner_group);
    EXPECT_EQ(gated[i].lanes, plain[i].lanes);
  }
}

// With every group closed the pass touches nothing.
TEST(GatedPairTraversalApply, AClosedGateMakesNoCalls) {
  TwoGroups pairs;
  std::vector<PairCall> calls;
  GatedPairTraversal<Direction::kForward, 4>::Apply(
      RecordingPairs{&calls},
      size_t{99},
      pairs.Topology(),
      PairGateArchetype{false}
  );
  EXPECT_TRUE(calls.empty());
}

// A reduction's Initialize still starts its value when every group is
// skipped: the passes over bodies may add to it after.
TEST(GatedPairTraversalInitOp, InitializesEvenWithEveryGroupClosed) {
  TwoGroups pairs;
  size_t seen = 999;
  GatedPairTraversal<Direction::kForward, 4>::InitOp(
      RecordingInitOp{&seen},
      size_t{99},
      pairs.Topology(),
      PairGateArchetype{false}
  );
  EXPECT_EQ(seen, 0U);
}

namespace {

// Two lane groups of Stride pairs each, every lane a pair: source row 0
// against rows Stride.., then source row 1 against rows 2 * Stride.. --
// visited with only the second group open.
template <size_t Stride>
void ExpectOnlyTheSecondGroupVisited() {
  std::vector<size_t> sources(2 * Stride, 0);
  std::vector<size_t> partners(2 * Stride);
  for (size_t i = 0; i < 2 * Stride; ++i) {
    sources[i] = i < Stride ? 0 : 1;
    partners[i] = Stride + i;
  }
  const PairTopology pairs(JointTopology(sources, Stride), partners);
  std::vector<PairCall> calls;
  GatedPairTraversal<Direction::kForward, Stride>::Apply(
      RecordingPairs{&calls}, size_t{99}, pairs, ListGate{{false, true}}
  );
  ASSERT_EQ(calls.size(), 1U);
  EXPECT_EQ(calls[0].group, 1U);
  EXPECT_EQ(calls[0].source, 1U);
  EXPECT_EQ(calls[0].partner_group, 2U);
  EXPECT_EQ(calls[0].lanes, (std::uint64_t{1} << Stride) - 1);
}

}  // namespace

// The same at the AVX2 lane count, and at 32 lanes.
TEST(GatedPairTraversalStride, VisitsOnlyOpenGroupsAtLaneEight) {
  ExpectOnlyTheSecondGroupVisited<8>();
}

// 32 lanes fill the lane word past 31 bits.
TEST(GatedPairTraversalStride, VisitsOnlyOpenGroupsAtLaneThirtyTwo) {
  ExpectOnlyTheSecondGroupVisited<32>();
}
