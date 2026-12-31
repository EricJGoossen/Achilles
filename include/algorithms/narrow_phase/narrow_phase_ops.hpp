// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The narrow phase: its ops.

#pragma once

#include <array>

#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::narrow_phase {

// Clears a lane group's contact bits: no contact in any slot of any lane. The
// contact op runs only on groups with a candidate, so every group is cleared
// first, rather than left at whatever an earlier tick wrote.
// Example: Ops<OpWalk<ClearContactsOp, PairBatched>>{{}}
struct ClearContactsOp {
  using FieldEnum = NarrowPhaseField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kContactActive, ArgIndex::kTarget},
  };

  // Clears the group's word.
  // Example: op(&active);
  void operator()(ContactActiveMask* active_out) const {
    *active_out = ContactActiveMask{};
  }
};
static_assert(
    engine::spec::OpLike<ClearContactsOp>,
    "ClearContactsOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<ClearContactsOp, NarrowPhaseView>,
    "ClearContactsOp's operator() must line up with kInputs/kOutputs"
);

// Contacts between sphere-swept boxes: one source body against a lane group
// of partners, in the world frame. MuJoCo's sphere-box, capsule-box and
// box-box colliders merged: distances are between the inner boxes, less both
// radii, and every case is computed in every lane and one selected, never
// branched on (the definition says which). Each slot's point is midway
// between the surfaces; a slot is active when the pair is a candidate, the
// point is new, and its distance is within m_s + m_t. A barrel (a crown above
// 0) collides as the one sphere of its own nearest the other shape.
// Example: Ops<OpWalk<ComputeSweptBoxContactOp, PairBatched>>{{}}
struct ComputeSweptBoxContactOp {
  using FieldEnum = NarrowPhaseField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 11> kInputs = {
      ArgData{FieldEnum::kWorldShapePose, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionExtents, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionRadius, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionMargin, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionCrown, ArgIndex::kPartner},
      ArgData{FieldEnum::kWorldShapePose, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionExtents, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionRadius, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionMargin, ArgIndex::kSource},
      ArgData{FieldEnum::kCollisionCrown, ArgIndex::kSource},
      ArgData{FieldEnum::kBoundsOverlap, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 4> kOutputs = {
      ArgData{FieldEnum::kContactNormal, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactDistance, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactPoint, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactActive, ArgIndex::kTarget},
  };

  // Writes the pair's normal and every slot's distance, point and active bit.
  // Example: op(x_t, h_t, r_t, m_t, R_t, x_s, h_s, r_s, m_s, R_s, c, &n, &d,
  //             &p, &on);
  void operator()(
      const Transform& x_target,
      const Vector3& h_target,
      const Scalar& r_target,
      const Scalar& m_target,
      const Scalar& crown_target,
      const Transform& x_source,
      const Vector3& h_source,
      const Scalar& r_source,
      const Scalar& m_source,
      const Scalar& crown_source,
      const LaneMask& candidate,
      Vector3* normal_out,
      ContactDistances* distance_out,
      ContactPoints* point_out,
      ContactActiveMask* active_out
  ) const;
};
static_assert(
    engine::spec::OpLike<ComputeSweptBoxContactOp>,
    "ComputeSweptBoxContactOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<ComputeSweptBoxContactOp, NarrowPhaseView>,
    "ComputeSweptBoxContactOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::narrow_phase
