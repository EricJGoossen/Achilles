// The Euler ops: the velocity kick and the position update.
#pragma once

#include "algorithms/euler/euler_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::euler {

struct IntegrateVelocityOp {
  using FieldEnum = EulerField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  explicit IntegrateVelocityOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };

  void operator()(const Acceleration& qdd, Velocity* qd_out) const;

 private:
  ScalarOperationT dt_;
};
static_assert(
    engine::spec::OpLike<IntegrateVelocityOp>,
    "IntegrateVelocityOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpArgsMatchView<IntegrateVelocityOp, EulerView>,
    "IntegrateVelocityOp's operator() must line up with kInputs/kOutputs"
);

// Integrates the joint's velocity into its pose by composing on the SE(3)
// manifold rather than adding into raw coordinates: qd (in the joint's own
// generalized coordinates) is lifted into a real spatial twist via S, then
// exponentiated into an incremental Transform and composed onto the
// existing pose. This is the position-side counterpart of
// IntegrateVelocityOp, but composition (`*`) replaces addition because a
// pose isn't a vector space the way a velocity is -- see
// domain/spatial/transform.hpp's Exp and aba_ops.cpp's PropagateVelocityOp,
// which now consumes kJointPosition directly as x_joint with no Exp step
// of its own.
struct IntegratePositionOp {
  using FieldEnum = EulerField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  explicit IntegratePositionOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
  };

  void operator()(
      const MotionSubspace& S, const Velocity& qd, Transform* x_joint_out
  ) const;

 private:
  ScalarOperationT dt_;
};
static_assert(
    engine::spec::OpLike<IntegratePositionOp>,
    "IntegratePositionOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpArgsMatchView<IntegratePositionOp, EulerView>,
    "IntegratePositionOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::euler
