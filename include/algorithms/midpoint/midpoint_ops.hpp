// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implicit midpoint: its ops.

#pragma once

#include <array>

#include "algorithms/midpoint/midpoint_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::midpoint {

// Snapshots the tick's starting state into the scratch fields and seeds the
// estimate qd_{n+1} = qd_n.
// Example: Ops<OpWalk<BeginStepOp, Linear>>{BeginStepOp()}
struct BeginStepOp {
  using FieldEnum = MidpointField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kNextVelocity, ArgIndex::kTarget},
  };

  // Copies q and qd into the start fields and qd into the estimate.
  // Example: op(q, qd, &q_start, &qd_start, &qd_next);
  void operator()(
      const Transform& q,
      const Velocity& qd,
      Transform* q_start_out,
      Velocity* qd_start_out,
      Velocity* qd_next_out
  ) const;
};
static_assert(
    engine::spec::OpLike<BeginStepOp>, "BeginStepOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<BeginStepOp, MidpointView>,
    "BeginStepOp's operator() must line up with kInputs/kOutputs"
);

// Writes the trial for the current estimate into the fields ABA reads:
// qd_mid = (qd_n + qd_{n+1}) / 2, q_mid = q_n * Exp(S qd_mid dt/2). The trial
// is discarded within the tick, so it isn't renormalized.
// Example: Ops<OpWalk<MidpointTrialOp, Linear>>{MidpointTrialOp(dt)}
struct MidpointTrialOp {
  using FieldEnum = MidpointField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: MidpointTrialOp op(0.002F);
  explicit MidpointTrialOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kNextVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  // Writes q_mid and qd_mid.
  // Example: op(S, q_start, qd_start, qd_next, &q, &qd);
  void operator()(
      const MotionSubspace& S,
      const Transform& q_start,
      const Velocity& qd_start,
      const Velocity& qd_next,
      Transform* q_out,
      Velocity* qd_out
  ) const;

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(
    engine::spec::OpLike<MidpointTrialOp>,
    "MidpointTrialOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<MidpointTrialOp, MidpointView>,
    "MidpointTrialOp's operator() must line up with kInputs/kOutputs"
);

// One fixed-point update from ABA's acceleration at the trial:
// qd_{n+1} = qd_n + qdd_mid dt.
// Example: Ops<OpWalk<UpdateNextVelocityOp, Linear>>{UpdateNextVelocityOp(dt)}
struct UpdateNextVelocityOp {
  using FieldEnum = MidpointField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: UpdateNextVelocityOp op(0.002F);
  explicit UpdateNextVelocityOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kNextVelocity, ArgIndex::kTarget},
  };

  // Writes the new estimate of qd_{n+1}.
  // Example: op(qd_start, qdd_mid, &qd_next);
  void operator()(
      const Velocity& qd_start,
      const Acceleration& qdd_mid,
      Velocity* qd_next_out
  ) const;

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(
    engine::spec::OpLike<UpdateNextVelocityOp>,
    "UpdateNextVelocityOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<UpdateNextVelocityOp, MidpointView>,
    "UpdateNextVelocityOp's operator() must line up with kInputs/kOutputs"
);

// Commits the converged result: q_{n+1} = q_n * Exp(S qd_mid dt), the full-dt
// exponential rather than each trial's half-dt one, and qd_{n+1} as estimated.
// Example: Ops<OpWalk<CommitOp, Linear>>{CommitOp(dt)}
struct CommitOp {
  using FieldEnum = MidpointField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: CommitOp op(0.002F);
  explicit CommitOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kStartVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kNextVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  // Writes q_{n+1} and qd_{n+1}.
  // Example: op(S, q_start, qd_start, qd_next, &q, &qd);
  void operator()(
      const MotionSubspace& S,
      const Transform& q_start,
      const Velocity& qd_start,
      const Velocity& qd_next,
      Transform* q_out,
      Velocity* qd_out
  ) const;

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(
    engine::spec::OpLike<CommitOp>, "CommitOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<CommitOp, MidpointView>,
    "CommitOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::midpoint
