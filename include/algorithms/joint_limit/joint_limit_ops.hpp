// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The joint limit detector: its ops.

#pragma once

#include <array>

#include "algorithms/joint_limit/joint_limit_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"

namespace achilles::algorithms::joint_limit {

// Fills a joint's limit rows: per DOF, theta = S^T Log(q), its distance to the
// nearer end of [lower, upper], which end that is, and whether the DOF is
// limited and within the margin (joint_limit_data.hpp).
// Example: Ops<OpWalk<DetectJointLimitOp, Linear>>{DetectJointLimitOp{}}
struct DetectJointLimitOp {
  using FieldEnum = JointLimitField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointLimited, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointRangeLower, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointRangeUpper, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointLimitMargin, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kLimitDistance, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSide, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitActive, ArgIndex::kTarget},
  };

  // Computes every DOF's distance, side and active bit.
  // Example: op(S, q, limited, lower, upper, margin, &d, &side, &active);
  void operator()(
      const MotionSubspace& S,
      const Transform& q,
      const Mat6Mask& limited,
      const JointCoordinates& lower,
      const JointCoordinates& upper,
      const Scalar& margin,
      JointCoordinates* distance_out,
      JointCoordinates* side_out,
      Mat6Mask* active_out
  ) const;
};
static_assert(
    engine::spec::OpLike<DetectJointLimitOp>,
    "DetectJointLimitOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<DetectJointLimitOp, JointLimitView>,
    "DetectJointLimitOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::joint_limit
