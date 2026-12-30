// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Runge-Kutta 4: its ops.

#pragma once

#include <array>

#include "algorithms/rk4/rk4_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::rk4 {

// Snapshots the tick's starting state into the scratch fields and zeroes both
// sums. The current (q, qd) is left alone: it's stage 1's state.
// Example: Ops<OpWalk<BeginStepOp, Linear>>{BeginStepOp()}
struct BeginStepOp {
  using FieldEnum = RK4Field;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 4> kOutputs = {
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kVelocitySum, ArgIndex::kTarget},
      ArgData{FieldEnum::kAccelerationSum, ArgIndex::kTarget},
  };

  // Copies q and qd into the start fields and zeroes the sums.
  // Example: op(q, qd, &q_start, &qd_start, &qd_sum, &qdd_sum);
  void operator()(
      const Transform& q,
      const Velocity& qd,
      Transform* q_start_out,
      Velocity* qd_start_out,
      Velocity* qd_sum_out,
      Acceleration* qdd_sum_out
  ) const;
};
static_assert(
    engine::spec::OpLike<BeginStepOp>, "BeginStepOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<BeginStepOp, RK4View>,
    "BeginStepOp's operator() must line up with kInputs/kOutputs"
);

// Folds the stage just evaluated into both sums with its RK4 weight (1, 2, 2,
// 1): k_v is the stage's qd, k_a the qdd ABA solved at that state. The sums'
// incoming values are the running totals.
// Example: Ops<OpWalk<AccumulateStageOp, Linear>>{AccumulateStageOp(2.0F)}
struct AccumulateStageOp {
  using FieldEnum = RK4Field;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op adding with `weight`.
  //
  // weight: the stage's RK4 weight.
  // Example: AccumulateStageOp op(2.0F);
  explicit AccumulateStageOp(ScalarOperationT weight) : weight_(weight) {}

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kVelocitySum, ArgIndex::kTarget},
      ArgData{FieldEnum::kAccelerationSum, ArgIndex::kTarget},
  };

  // Adds weight * (qd, qdd) onto the sums.
  // Example: op(qd, qdd, &qd_sum, &qdd_sum);
  void operator()(
      const Velocity& qd,
      const Acceleration& qdd,
      Velocity* qd_sum_out,
      Acceleration* qdd_sum_out
  ) const;

 private:
  ScalarOperationT weight_;  // the stage's RK4 weight
};
static_assert(
    engine::spec::OpLike<AccumulateStageOp>,
    "AccumulateStageOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<AccumulateStageOp, RK4View>,
    "AccumulateStageOp's operator() must line up with kInputs/kOutputs"
);

// Writes the next stage's state from the tick's start over h (dt/2 for stages
// 2 and 3, dt for 4): q = q_n * Exp(S k_v h), qd = qd_n + k_a h. k_v is
// kJointVelocity's incoming value, read before it's overwritten. The position
// composes on SE(3), as Euler's IntegratePositionOp does.
// Example: Ops<OpWalk<AdvanceStageOp, Linear>>{AdvanceStageOp(dt / 2)}
struct AdvanceStageOp {
  using FieldEnum = RK4Field;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op advancing over `dt`.
  //
  // dt: the stage's h, in s.
  // Example: AdvanceStageOp op(0.001F);
  explicit AdvanceStageOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  // Writes the next stage's q and qd.
  // Example: op(S, q_start, qd_start, qdd, &q, &qd);
  void operator()(
      const MotionSubspace& S,
      const Transform& q_start,
      const Velocity& qd_start,
      const Acceleration& qdd,
      Transform* q_out,
      Velocity* qd_out
  ) const;

 private:
  ScalarOperationT dt_;  // the step, in s
};
static_assert(
    engine::spec::OpLike<AdvanceStageOp>,
    "AdvanceStageOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<AdvanceStageOp, RK4View>,
    "AdvanceStageOp's operator() must line up with kInputs/kOutputs"
);

// Commits the blended step: qd_{n+1} = qd_n + dt/6 sum(k_a) and
// q_{n+1} = q_n * Exp(S dt/6 sum(k_v)), one exponential of the blended twist
// rather than four composed ones.
// Example: Ops<OpWalk<CommitOp, Linear>>{CommitOp(dt)}
struct CommitOp {
  using FieldEnum = RK4Field;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: CommitOp op(0.002F);
  explicit CommitOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 5> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kVelocitySum, ArgIndex::kTarget},
      ArgData{FieldEnum::kAccelerationSum, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  // Writes q_{n+1} and qd_{n+1}.
  // Example: op(S, q_start, qd_start, qd_sum, qdd_sum, &q, &qd);
  void operator()(
      const MotionSubspace& S,
      const Transform& q_start,
      const Velocity& qd_start,
      const Velocity& qd_sum,
      const Acceleration& qdd_sum,
      Transform* q_out,
      Velocity* qd_out
  ) const;

 private:
  ScalarOperationT dt_;  // the step, in s
};
static_assert(
    engine::spec::OpLike<CommitOp>, "CommitOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<CommitOp, RK4View>,
    "CommitOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::rk4
