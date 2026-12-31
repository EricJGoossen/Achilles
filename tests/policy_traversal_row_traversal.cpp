// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/policy/traversal/row_traversal.hpp.
#include <gtest/gtest.h>

#include <cstddef>
#include <type_traits>
#include <utility>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/segmented_topology.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "support/topology_archetype.hpp"

using achilles::policy::traversal::BackwardLinearTraversal;
using achilles::policy::traversal::BackwardTreeTraversal;
using achilles::policy::traversal::Direction;
using achilles::policy::traversal::ForwardLinearTraversal;
using achilles::policy::traversal::ForwardTreeTraversal;
using achilles::policy::traversal::TraversalLike;
using achilles::test_support::TopologyArchetype;

namespace {

// Has a Size() but, unlike a bare size_t, no implicit conversion to
// size_t -- the shape a real JointTopology has (Size() + operator[], no
// operator size_t()). Used to prove LinearTraversal::Apply actually
// accepts "anything with a Size()" the way its own doc comment promises,
// not just a literal size_t.
struct SizeOnlyArchetype {
  size_t count;
  size_t Size() const { return count; }
};

// InitOp calls `op.Initialize(...)` by name (see TreeTraversal::InitOp/
// LinearTraversal::InitOp in policy/traversal/row_traversal.hpp) -- unlike
// Apply, which takes any two/one-argument callable, InitOp specifically
// requires an object with an Initialize method, so a bare lambda won't do here.
struct RecordingInitOp {
  size_t* seen;
  void Initialize(size_t base_index) const { *seen = base_index; }
};

}  // namespace

// Each named traversal walks the direction its name says.
TEST(TraversalDirectionMetadata, KDirectionMatchesTheTemplateArgument) {
  EXPECT_EQ(ForwardTreeTraversal::kDirection, Direction::kForward);
  EXPECT_EQ(BackwardTreeTraversal::kDirection, Direction::kBackward);
  EXPECT_EQ(ForwardLinearTraversal::kDirection, Direction::kForward);
  EXPECT_EQ(BackwardLinearTraversal::kDirection, Direction::kBackward);
}

// TreeTraversal::Apply calls its callable with (target_index,
// topology[target_index]) for every index, 0..Size()-1 forward or the
// reverse order backward -- this is the two-argument shape
// OpInvoker::operator()(target_index, parent_index) expects (see
// engine_op_invoker_algorithm_step.cpp for that pairing exercised for real).
TEST(TreeTraversalApply, ForwardVisitsEachIndexOnceInOrderWithItsParent) {
  TopologyArchetype topology{{10, 0, 1}};  // joint i's parent = parents[i]
  std::vector<std::pair<size_t, size_t>> calls;

  ForwardTreeTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      topology
  );

  ASSERT_EQ(calls.size(), 3U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{0, 10}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
  EXPECT_EQ(calls[2], (std::pair<size_t, size_t>{2, 1}));
}

// Leaves come before their parents, each row once: ABA's inertia pass.
TEST(TreeTraversalApply, BackwardVisitsEachIndexOnceInReverseOrder) {
  TopologyArchetype topology{{10, 0, 1}};
  std::vector<std::pair<size_t, size_t>> calls;

  BackwardTreeTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      topology
  );

  ASSERT_EQ(calls.size(), 3U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{2, 1}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
  EXPECT_EQ(calls[2], (std::pair<size_t, size_t>{0, 10}));
}

// InitOp always calls Initialize with topology[0] alone, for either
// direction -- there is exactly one "base" row per topology, independent
// of which way a later real pass over it walks.
TEST(TreeTraversalInitOp, AlwaysUsesTopologyIndexZero) {
  TopologyArchetype topology{{42, 0, 1}};

  size_t forward_seen = 999;
  ForwardTreeTraversal::InitOp(RecordingInitOp{&forward_seen}, topology);
  EXPECT_EQ(forward_seen, 42U);

  size_t backward_seen = 999;
  BackwardTreeTraversal::InitOp(RecordingInitOp{&backward_seen}, topology);
  EXPECT_EQ(backward_seen, 42U);
}

// An empty topology has no row 0 to initialize -- topology[0] would be
// out of range, so InitOp must skip calling Initialize rather than
// indexing into an empty topology.
TEST(TreeTraversalInitOp, SkipsInitializeWhenTopologyIsEmpty) {
  TopologyArchetype topology{{}};

  size_t seen = 999;
  ForwardTreeTraversal::InitOp(RecordingInitOp{&seen}, topology);
  EXPECT_EQ(seen, 999U);
}

// Backward Apply's loop is `for (size_t j = size; j-- > 0;)` -- with
// size == 0, the comparison is false before any decrement is observed, so
// no call happens, but this relies on evaluation order rather than an
// explicit `size == 0` guard. Locks in that this stays call-free (rather
// than, say, wrapping around and iterating size_t's full range) if that
// loop is ever rewritten.
TEST(TreeTraversalApply, EmptyTopologyMakesNoCalls) {
  TopologyArchetype topology{{}};
  std::vector<std::pair<size_t, size_t>> calls;

  ForwardTreeTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      topology
  );
  BackwardTreeTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      topology
  );

  EXPECT_TRUE(calls.empty());
}

// LinearTraversal::Apply calls its callable with the same index twice --
// (target, parent) both equal to the bare index, per its own doc comment
// ("a parentless field... reads/writes itself either way") -- the shape
// OpInvoker::operator()(target_index, parent_index) needs, since Pass
// (algorithm_step.hpp) always pairs a Traversal with a real OpInvoker.
// See engine_op_invoker_algorithm_step.cpp for that pairing exercised for real.
TEST(
    LinearTraversalApply, ForwardVisitsEachIndexOnceInOrderTargetEqualsParent
) {
  std::vector<std::pair<size_t, size_t>> calls;
  ForwardLinearTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      3
  );
  EXPECT_EQ(
      calls, (std::vector<std::pair<size_t, size_t>>{{0, 0}, {1, 1}, {2, 2}})
  );
}

// A backward linear walk visits every row once, last first.
TEST(LinearTraversalApply, BackwardVisitsEachIndexOnceInReverseOrder) {
  std::vector<std::pair<size_t, size_t>> calls;
  BackwardLinearTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      3
  );
  EXPECT_EQ(
      calls, (std::vector<std::pair<size_t, size_t>>{{2, 2}, {1, 1}, {0, 0}})
  );
}

// LinearTraversal::Apply takes anything with a Size(), such as a real
// JointTopology (Size() + operator[], no operator size_t()), not only a
// plain size_t: it dispatches on whether its argument has Size().
TEST(LinearTraversalApply, AcceptsATopologyLikeSizeArgument) {
  std::vector<std::pair<size_t, size_t>> calls;
  ForwardLinearTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      SizeOnlyArchetype{3}
  );
  EXPECT_EQ(
      calls, (std::vector<std::pair<size_t, size_t>>{{0, 0}, {1, 1}, {2, 2}})
  );
}

// Same evaluation-order concern as TreeTraversalApply's empty case, for
// LinearTraversal's identically-shaped `for (size_t j = size; j-- > 0;)`
// loop.
TEST(LinearTraversalApply, ZeroSizeMakesNoCalls) {
  std::vector<std::pair<size_t, size_t>> calls;

  ForwardLinearTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      0
  );
  BackwardLinearTraversal::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      0
  );

  EXPECT_TRUE(calls.empty());
}

// A linear pass seeds its one base row, at index 0.
TEST(LinearTraversalInitOp, CallsWithZeroWhenNonEmpty) {
  size_t seen = 999;
  ForwardLinearTraversal::InitOp(RecordingInitOp{&seen}, 3);
  EXPECT_EQ(seen, 0U);
}

// A zero-length linear pass has no row 0 to initialize -- Apply itself
// would run zero iterations, so InitOp must skip calling Initialize rather
// than unconditionally touching index 0.
TEST(LinearTraversalInitOp, SkipsInitializeWhenEmpty) {
  size_t seen = 999;
  ForwardLinearTraversal::InitOp(RecordingInitOp{&seen}, 0);
  EXPECT_EQ(seen, 999U);
}

// Every tree and linear traversal satisfies the traversal concept.
TEST(TraversalLikeConcept, AllFourTraversalsSatisfyIt) {
  EXPECT_TRUE(TraversalLike<ForwardTreeTraversal>);
  EXPECT_TRUE(TraversalLike<BackwardTreeTraversal>);
  EXPECT_TRUE(TraversalLike<ForwardLinearTraversal>);
  EXPECT_TRUE(TraversalLike<BackwardLinearTraversal>);
}

// ---------------------------------------------------------------------------
// Stride: a batched Op's real, memory-backed topology is always sized in
// raw rows (JointLayout::PaddedSize()), but OpInvoker feeds a traversal's index
// straight into a batched View::Load/Store, which addresses storage in
// units of Stride-sized groups (see TreeTraversal's own comment). Every
// test above uses ForwardTreeTraversal/ForwardLinearTraversal (and their
// Backward counterparts), which hardcode Stride=1 -- there's no default to
// fall back on (Stride is a mandatory second template argument on
// TreeTraversal/LinearTraversal themselves) -- where group == raw row --
// these exercise Stride > 1 directly against TreeTraversal/LinearTraversal
// in isolation, independent of any real View/SimAllocator, at every lane
// size testing.md 9.4 requires (4, 8, 32).
// ---------------------------------------------------------------------------

static_assert(
    achilles::policy::traversal::TreeTraversal<Direction::kForward, 1>::
        kStride == 1
);
static_assert(
    achilles::policy::traversal::LinearTraversal<Direction::kForward, 1>::
        kStride == 1
);

namespace {

using achilles::policy::indexing::BroadcastIndex;
using achilles::policy::traversal::LinearTraversal;
using achilles::policy::traversal::TreeTraversal;

// `groups` positions, each Stride raw rows wide: lane i of group g's own
// Stride rows resolves to lane i of parent group `parent_group` -- the shape
// a real Layout produces for an archetype's own joints (every row within one
// Stride-sized group shares the same parent GROUP, lane for lane).
std::vector<size_t> MakeGroupedParents(
    size_t groups, size_t stride, size_t base_parent_group
) {
  std::vector<size_t> parents(groups * stride);
  for (size_t g = 0; g < groups; ++g) {
    size_t parent_group = (g == 0) ? base_parent_group : g - 1;
    for (size_t lane = 0; lane < stride; ++lane) {
      parents[(g * stride) + lane] = (parent_group * stride) + lane;
    }
  }
  return parents;
}

// The parent group a TreeTraversal handed: these lane-aligned topologies
// never share one parent row, so a BroadcastIndex here is a test failure.
size_t ParentGroup(size_t parent) { return parent; }
size_t ParentGroup(const BroadcastIndex& parent) {
  ADD_FAILURE() << "unexpected shared parent row " << parent.row;
  return parent.row;
}

}  // namespace

// At 4 lanes, a tree walks lane groups with their parents' groups.
TEST(TreeTraversalStride, ForwardDividesRawRowsIntoGroupsAtLaneFour) {
  constexpr size_t kStride = 4;
  TopologyArchetype topology{
      MakeGroupedParents(2, kStride, /*base_parent_group=*/10)
  };
  std::vector<std::pair<size_t, size_t>> calls;

  TreeTraversal<Direction::kForward, kStride>::Apply(
      [&](size_t target, const auto& parent) {
        calls.emplace_back(target, ParentGroup(parent));
      },
      topology
  );

  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{0, 10}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
}

// At 8 lanes, a tree walks lane groups with their parents' groups.
TEST(TreeTraversalStride, ForwardDividesRawRowsIntoGroupsAtLaneEight) {
  constexpr size_t kStride = 8;
  TopologyArchetype topology{
      MakeGroupedParents(3, kStride, /*base_parent_group=*/99)
  };
  std::vector<std::pair<size_t, size_t>> calls;

  TreeTraversal<Direction::kForward, kStride>::Apply(
      [&](size_t target, const auto& parent) {
        calls.emplace_back(target, ParentGroup(parent));
      },
      topology
  );

  ASSERT_EQ(calls.size(), 3U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{0, 99}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
  EXPECT_EQ(calls[2], (std::pair<size_t, size_t>{2, 1}));
}

// At 32 lanes, a tree walks lane groups with their parents' groups.
TEST(TreeTraversalStride, ForwardDividesRawRowsIntoGroupsAtLaneThirtyTwo) {
  constexpr size_t kStride = 32;
  TopologyArchetype topology{
      MakeGroupedParents(2, kStride, /*base_parent_group=*/5)
  };
  std::vector<std::pair<size_t, size_t>> calls;

  TreeTraversal<Direction::kForward, kStride>::Apply(
      [&](size_t target, const auto& parent) {
        calls.emplace_back(target, ParentGroup(parent));
      },
      topology
  );

  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{0, 5}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
}

// Direction and Stride are independent knobs -- backward order still holds
// once Stride > 1 groups (rather than raw rows) are what's being reversed.
TEST(TreeTraversalStride, BackwardVisitsGroupsInReverseOrder) {
  constexpr size_t kStride = 8;
  TopologyArchetype topology{
      MakeGroupedParents(3, kStride, /*base_parent_group=*/99)
  };
  std::vector<std::pair<size_t, size_t>> calls;

  TreeTraversal<Direction::kBackward, kStride>::Apply(
      [&](size_t target, const auto& parent) {
        calls.emplace_back(target, ParentGroup(parent));
      },
      topology
  );

  ASSERT_EQ(calls.size(), 3U);
  EXPECT_EQ(calls[0], (std::pair<size_t, size_t>{2, 1}));
  EXPECT_EQ(calls[1], (std::pair<size_t, size_t>{1, 0}));
  EXPECT_EQ(calls[2], (std::pair<size_t, size_t>{0, 99}));
}

// InitOp seeds from topology[0] -- a raw row -- so it must divide by Stride
// too, the same as every real Apply step's own parent value.
TEST(TreeTraversalStride, InitOpDividesRawRowByStride) {
  constexpr size_t kStride = 4;
  TopologyArchetype topology{
      MakeGroupedParents(2, kStride, /*base_parent_group=*/10)
  };

  size_t seen = 999;
  TreeTraversal<Direction::kForward, kStride>::InitOp(
      RecordingInitOp{&seen}, topology
  );
  EXPECT_EQ(seen, 10U);
}

// Copies of an archetype attached to one single-copy joint: every real lane
// of their group hangs off that one row, so the group is handed it as a
// BroadcastIndex -- naming only the real lanes, since padding lanes (parent:
// the base row) must not add into it. An archetype's own lane-aligned
// groups are still handed their parent group.
TEST(TreeTraversalStride, CopiesSharingOneParentRowGetItBroadcast) {
  constexpr size_t kStride = 4;
  // group 0: lane-aligned under group 2; group 1: three copies of row 9,
  // then one padding lane under the base row.
  TopologyArchetype topology{{8, 9, 10, 11, 9, 9, 9, 0}};
  std::vector<size_t> aligned;
  std::vector<BroadcastIndex> shared;

  TreeTraversal<Direction::kForward, kStride>::Apply(
      [&](size_t /*target*/, const auto& parent) {
        if constexpr (std::is_same_v<
                          std::decay_t<decltype(parent)>,
                          BroadcastIndex>) {
          shared.push_back(parent);
        } else {
          aligned.push_back(parent);
        }
      },
      topology
  );

  ASSERT_EQ(aligned.size(), 1U);
  EXPECT_EQ(aligned[0], 2U);
  ASSERT_EQ(shared.size(), 1U);
  EXPECT_EQ(shared[0].row, 9U);
  EXPECT_EQ(shared[0].lanes, 0b0111U);
}

// LinearTraversal's own Stride: `size` is a raw count (e.g. a linear pool's
// own instance count), so Apply must walk size/Stride groups, not size raw
// steps -- the same grouping TreeTraversal applies to a topology's rows.
TEST(LinearTraversalStride, ForwardDividesSizeIntoGroups) {
  constexpr size_t kStride = 4;
  std::vector<std::pair<size_t, size_t>> calls;

  LinearTraversal<Direction::kForward, kStride>::Apply(
      [&](size_t target, size_t parent) { calls.emplace_back(target, parent); },
      3 * kStride
  );

  EXPECT_EQ(
      calls, (std::vector<std::pair<size_t, size_t>>{{0, 0}, {1, 1}, {2, 2}})
  );
}

// ---------------------------------------------------------------------------

namespace {

using achilles::domain::layout::JointLayout;
using achilles::domain::topology::JointTopology;
using achilles::domain::topology::SegmentedTopology;
using achilles::policy::traversal::LinkedSegmentScanTraversal;
using achilles::policy::traversal::LinkedTraversal;
using achilles::policy::traversal::SegmentTraversal;
using achilles::policy::traversal::SelfSegmentTraversal;

struct RecordingRows {
  std::vector<std::pair<size_t, size_t>>* calls;
  void operator()(size_t target, size_t source) const {
    calls->emplace_back(target, source);
  }
};

struct ScanCall {
  size_t target;
  size_t source;
  size_t scene;
};

struct RecordingScan {
  std::vector<ScanCall>* calls;
  void operator()(size_t target, size_t source, size_t scene) const {
    calls->push_back({target, source, scene});
  }
};

// Five list rows in two segments, [0, 2) and [2, 5), each linked to a row
// of some other ordering.
struct TwoLists {
  std::vector<size_t> links = {10, 11, 12, 13, 14};
  std::vector<size_t> segments = {0, 2, 5};
  SegmentedTopology Topology() const {
    return {JointTopology(links, 1), segments};
  }
};

// Three rows of a scene, the middle one padding.
struct Scene {
  static constexpr size_t kNo = achilles::domain::layout::kNoParent;
  std::vector<size_t> offsets = {0, 2};
  std::vector<size_t> sorted = {0, 2};
  std::vector<achilles::domain::layout::JointRef> joints = {
      {0, 0}, {kNo, kNo}, {0, 1}
  };
  JointLayout Layout() const { return {offsets, sorted, joints}; }
};

}  // namespace

// Each attachment row is handed the joint row it's mounted on.
TEST(LinkedTraversalApply, HandsEachRowItsLink) {
  TwoLists lists;
  std::vector<std::pair<size_t, size_t>> calls;
  LinkedTraversal::Apply(RecordingRows{&calls}, lists.Topology());
  ASSERT_EQ(calls.size(), 5U);
  EXPECT_EQ(calls[3], (std::pair<size_t, size_t>{3, 13}));
}

// A kind's pass must never touch another kind's records.
TEST(SegmentTraversalApply, VisitsOnlyItsSegmentsRows) {
  TwoLists lists;
  std::vector<std::pair<size_t, size_t>> linked;
  SegmentTraversal<1>::Apply(RecordingRows{&linked}, lists.Topology());
  ASSERT_EQ(linked.size(), 3U);
  EXPECT_EQ(linked.front(), (std::pair<size_t, size_t>{2, 12}));
  EXPECT_EQ(linked.back(), (std::pair<size_t, size_t>{4, 14}));

  std::vector<std::pair<size_t, size_t>> self;
  SelfSegmentTraversal<0>::Apply(RecordingRows{&self}, lists.Topology());
  ASSERT_EQ(self.size(), 2U);
  EXPECT_EQ(self.back(), (std::pair<size_t, size_t>{1, 1}));
}

// A scanning sensor sees every real body once, never a padding row.
TEST(LinkedSegmentScanTraversalApply, PairsEachRowWithEveryRealSceneRow) {
  TwoLists lists;
  Scene scene;
  std::vector<ScanCall> calls;
  LinkedSegmentScanTraversal<0>::Apply(
      RecordingScan{&calls}, lists.Topology(), scene.Layout()
  );
  // Two rows times the two real scene rows; the padding row is skipped.
  ASSERT_EQ(calls.size(), 4U);
  EXPECT_EQ(calls[0].scene, 0U);
  EXPECT_EQ(calls[1].scene, 2U);
  EXPECT_EQ(calls[2].target, 1U);
  EXPECT_EQ(calls[2].source, 11U);
}

// With no scene, there's nothing for a scan to seed.
TEST(LinkedSegmentScanTraversalInitOp, SkipsInitializeWithNoSceneToScan) {
  TwoLists lists;
  size_t seen = 999;
  LinkedSegmentScanTraversal<0>::InitOp(
      RecordingInitOp{&seen}, lists.Topology()
  );
  EXPECT_EQ(seen, 999U);
}
