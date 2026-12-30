// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The broad phase: its ops.

#pragma once

#include <array>

#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"
#include "policy/range/all_range.hpp"
#include "policy/range/segment_range.hpp"
#include "policy/scan/base_scan.hpp"
#include "policy/scan/no_scan.hpp"
#include "policy/scan/row_scan.hpp"
#include "policy/source/link_source.hpp"
#include "policy/source/pair_source.hpp"
#include "policy/source/parent_source.hpp"
#include "policy/source/self_source.hpp"

namespace achilles::algorithms::broad_phase {

// Derives a body's world-axis-aligned bound from its sphere-swept box, and
// writes the shape's world pose x_world x_shape for the narrow phase. A zero
// x_shape rotation reads as identity. The inner box's half-extents are |R| h
// (Arvo's bound, exact for a box); radius and margin add unrotated. Branchless,
// so every lane runs the same instructions.
// Example: Ops<OpWalk<ComputeSweptBoxBoundsOp, Linear>>{{}}
struct ComputeSweptBoxBoundsOp {
  using FieldEnum = BroadPhaseField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 5> kInputs = {
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kCollisionPose, ArgIndex::kTarget},
      ArgData{FieldEnum::kCollisionExtents, ArgIndex::kTarget},
      ArgData{FieldEnum::kCollisionRadius, ArgIndex::kTarget},
      ArgData{FieldEnum::kCollisionMargin, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kWorldShapePose, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldBoundCenter, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldBoundExtents, ArgIndex::kTarget},
  };

  // Writes the shape's world pose, bound center and bound half-extents.
  // Example: op(x_world, x_shape, h, r, m, &x_world_shape, &c_world, &h_world);
  void operator()(
      const Transform& x_world,
      const Transform& x_shape,
      const Vector3& h,
      const Scalar& radius,
      const Scalar& margin,
      Transform* x_world_shape_out,
      Vector3* c_world_out,
      Vector3* h_world_out
  ) const;
};
static_assert(
    engine::spec::OpLike<ComputeSweptBoxBoundsOp>,
    "ComputeSweptBoxBoundsOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<ComputeSweptBoxBoundsOp, BroadPhaseView>,
    "ComputeSweptBoxBoundsOp's operator() must line up with kInputs/kOutputs"
);

// Tests one source body's bound against a lane group of partners' at once:
// two boxes overlap when |c_t - c_s| <= h_t + h_s on every axis. A pair must
// also pass the group filter both ways and be a distinct, non-parent/child
// pair (policy::scan::PairStructure). The result packs into one LaneMask word,
// bit t for lane t, as a GPU warp ballot would.
// Example: Ops<OpWalk<TestBoundsOverlapOp, PairBatched>>{TestBoundsOverlapOp{}}
struct TestBoundsOverlapOp {
  using FieldEnum = BroadPhaseField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 8> kInputs = {
      ArgData{FieldEnum::kWorldBoundCenter, ArgIndex::kPartner},
      ArgData{FieldEnum::kWorldBoundExtents, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionGroup, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionMask, ArgIndex::kPartner},
      ArgData{FieldEnum::kWorldBoundCenter, ArgIndex::kSource},
      ArgData{FieldEnum::kWorldBoundExtents, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionGroup, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionMask, ArgIndex::kSource},
  };
  static constexpr std::array<ArgIndex, 1> kTraversalInputs = {
      ArgIndex::kStructure,
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kBoundsOverlap, ArgIndex::kTarget},
  };

  // Writes the lane group's overlap bits.
  // Example: op(c_t, h_t, g_t, m_t, c_s, h_s, g_s, m_s, structure, &overlap);
  void operator()(
      const Vector3& c_target,
      const Vector3& h_target,
      const CollisionGroupMask& group_target,
      const CollisionGroupMask& mask_target,
      const Vector3& c_source,
      const Vector3& h_source,
      const CollisionGroupMask& group_source,
      const CollisionGroupMask& mask_source,
      const policy::scan::PairStructure& structure,
      LaneMask* overlap_out
  ) const;
};
static_assert(
    engine::spec::OpLike<TestBoundsOverlapOp>,
    "TestBoundsOverlapOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<TestBoundsOverlapOp, BroadPhaseView>,
    "TestBoundsOverlapOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::broad_phase
