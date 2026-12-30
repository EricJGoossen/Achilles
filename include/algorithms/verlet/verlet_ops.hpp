// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Velocity Verlet: its ops.

#pragma once

#include <array>

#include "algorithms/sim_types.hpp"
#include "algorithms/verlet/verlet_data.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::verlet {

// One velocity kick, qd += qdd * dt: Euler's IntegrateVelocityOp update, run
// twice per tick at half the tick each (KickStep).
// Example: Ops<OpWalk<KickVelocityOp, Linear>>{KickVelocityOp(dt / 2)}
struct KickVelocityOp {
  using FieldEnum = VerletField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op kicking over `dt`.
  //
  // dt: the kick's length, in s.
  // Example: KickVelocityOp op(0.001F);
  explicit KickVelocityOp(ScalarOperationT dt) : dt_(dt) {}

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
    engine::spec::OpLike<KickVelocityOp>,
    "KickVelocityOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<KickVelocityOp, VerletView>,
    "KickVelocityOp's operator() must line up with kInputs/kOutputs"
);

// The full-tick drift between Verlet's kicks, from the half-kicked velocity:
// composes q with Exp(S qd dt) on SE(3), as Euler's IntegratePositionOp does.
// Example: Ops<OpWalk<DriftPositionOp, Linear>>{DriftPositionOp(dt)}
struct DriftPositionOp {
  using FieldEnum = VerletField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op drifting over `dt`.
  //
  // dt: the drift's length, in s.
  // Example: DriftPositionOp op(0.002F);
  explicit DriftPositionOp(ScalarOperationT dt) : dt_(dt) {}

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
    engine::spec::OpLike<DriftPositionOp>,
    "DriftPositionOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<DriftPositionOp, VerletView>,
    "DriftPositionOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::verlet
