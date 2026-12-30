// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::broad_phase's ops, lane for lane: a sphere-swept box's
// world bound, and two bounds' overlap under the group filter.
#include <gtest/gtest.h>

#include <cstdint>

#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/broad_phase/broad_phase_ops.hpp"
#include "algorithms/sim_types.hpp"
#include "policy/scan/base_scan.hpp"
#include "util/simd_ops.hpp"

using achilles::algorithms::kLanes;
using achilles::algorithms::LaneMask;
using achilles::algorithms::MathematicalT;
using achilles::algorithms::Quaternion;
using achilles::algorithms::Scalar;
using achilles::algorithms::Transform;
using achilles::algorithms::Vector3;
using achilles::algorithms::broad_phase::CollisionGroupMask;
using achilles::algorithms::broad_phase::ComputeSweptBoxBoundsOp;
using achilles::algorithms::broad_phase::TestBoundsOverlapOp;
using achilles::policy::scan::PairStructure;

namespace {

using B = MathematicalT;
using GroupStorage = achilles::util::MaskStorageFor<B>;

Vector3 V(float x, float y, float z) { return {B(x), B(y), B(z)}; }

Transform At(float x, float y, float z, const Quaternion& q) {
  return {V(x, y, z), q};
}

// Every lane in group (and mask) bit `bit`.
CollisionGroupMask Groups(int bits) {
  return CollisionGroupMask(GroupStorage(bits));
}

// Every lane a real pair.
constexpr std::uint64_t kAllLanes = (std::uint64_t{1} << kLanes) - 1;

}  // namespace

// An unrotated box's bound is its half-extents plus radius and margin on
// every axis, centered on the body; a zero shape rotation reads as identity
// so it can't zero the body's own out.
TEST(ComputeSweptBoxBoundsOp, BoundsTheSweptBoxPlusMargin) {
  const ComputeSweptBoxBoundsOp op;
  const Quaternion zero(B(0), B(0), B(0), B(0));
  Transform x_world_shape;
  Vector3 c;
  Vector3 h;
  op(At(1, 0, 0, Quaternion()),
     At(0, 0, 0, zero),
     V(1, 2, 3),
     Scalar(B(0.1F)),
     Scalar(B(0.05F)),
     &x_world_shape,
     &c,
     &h);
  EXPECT_FLOAT_EQ(c.X().get(0), 1.0F);
  EXPECT_FLOAT_EQ(h.X().get(0), 1.15F);
  EXPECT_FLOAT_EQ(h.Z().get(kLanes - 1), 3.15F);
  EXPECT_FLOAT_EQ(x_world_shape.Rotation().W().get(0), 1.0F);
}

// A quarter turn about z swaps the bound's x and y extents (Arvo's |R| h).
TEST(ComputeSweptBoxBoundsOp, RotatesTheInnerBoxsExtents) {
  const ComputeSweptBoxBoundsOp op;
  const float s = 0.70710678F;
  Transform x_world_shape;
  Vector3 c;
  Vector3 h;
  op(At(0, 0, 0, Quaternion(B(s), B(0), B(0), B(s))),
     At(0, 0, 0, Quaternion()),
     V(1, 2, 3),
     Scalar(B(0)),
     Scalar(B(0)),
     &x_world_shape,
     &c,
     &h);
  EXPECT_NEAR(h.X().get(0), 2.0F, 1e-5F);
  EXPECT_NEAR(h.Y().get(0), 1.0F, 1e-5F);
}

// Overlapping bounds whose groups admit each other set every real lane;
// apart, or filtered out, or not a real pair, sets none.
TEST(TestBoundsOverlapOp, SetsALaneOnlyForAnAdmittedOverlappingPair) {
  const TestBoundsOverlapOp op;
  LaneMask out;
  const auto test = [&](const Vector3& c_t, int group_t, std::uint64_t lanes) {
    op(c_t,
       V(1, 1, 1),
       Groups(group_t),
       Groups(1),
       V(0, 0, 0),
       V(1, 1, 1),
       Groups(1),
       Groups(1),
       PairStructure{lanes},
       &out);
    return static_cast<std::uint32_t>(out.AsStorage());
  };
  EXPECT_EQ(test(V(1.5F, 0, 0), 1, kAllLanes), kAllLanes);
  EXPECT_EQ(test(V(3.0F, 0, 0), 1, kAllLanes), 0U);  // apart
  EXPECT_EQ(test(V(1.5F, 0, 0), 2, kAllLanes), 0U);  // filtered out
  EXPECT_EQ(test(V(1.5F, 0, 0), 1, 0b1), 0b1U);      // one real lane
}
