// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Euler ops: the velocity kick and the position update.
#pragma once

#include "algorithms/euler/euler_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::euler {

// Integrates a joint's velocity by its acceleration over one tick:
// qd += qdd * dt.
// Example: Ops<OpWalk<IntegrateVelocityOp, Linear>>{IntegrateVelocityOp(dt)}
struct IntegrateVelocityOp {
  using FieldEnum = EulerField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op integrating over `dt`.
  //
  // dt: the step's length, in s.
  // Example: IntegrateVelocityOp op(0.002F);
  explicit IntegrateVelocityOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  // Adds qdd * dt onto the velocity.
  // Example: op(qdd, &qd);
  void operator()(const Acceleration& qdd, Velocity* qd_out) const;

 private:
  ScalarOperationT dt_;  // the step, in s
};
static_assert(
    engine::spec::OpLike<IntegrateVelocityOp>,
    "IntegrateVelocityOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<IntegrateVelocityOp, EulerView>,
    "IntegrateVelocityOp's operator() must line up with kInputs/kOutputs"
);

// Integrates a joint's pose by its velocity on SE(3): lifts qd into a twist
// through S, exponentiates it over dt and composes it onto the pose. A pose
// isn't a vector space, so composition replaces addition
// (domain/spatial/transform.hpp's Exp).
// Example: Ops<OpWalk<IntegratePositionOp, Linear>>{IntegratePositionOp(dt)}
struct IntegratePositionOp {
  using FieldEnum = EulerField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op integrating over `dt`.
  //
  // dt: the step's length, in s.
  // Example: IntegratePositionOp op(0.002F);
  explicit IntegratePositionOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
  };

  // Composes the pose with Exp(S qd dt).
  // Example: op(S, qd, &x_joint);
  void operator()(
      const MotionSubspace& S, const Velocity& qd, Transform* x_joint_out
  ) const;

 private:
  ScalarOperationT dt_;  // the step, in s
};
static_assert(
    engine::spec::OpLike<IntegratePositionOp>,
    "IntegratePositionOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<IntegratePositionOp, EulerView>,
    "IntegratePositionOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::euler
