// ABA, articulated-body dynamics: its ops.

#pragma once

#include <array>
#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/transform.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"

namespace achilles::algorithms::aba {

// Each pass below that needs to seed the reserved base row a root joint's
// parent index points at owns that responsibility itself, via
// kInitInputs/kInitOutputs/Initialize (see OpHasInit,
// engine/spec/op_contract.hpp) -- rather than a separate SeedBaseOp/Seeds
// pass that would need its own, out-of-band knowledge of exactly which fields
// every other pass reads from a parent index. PropagateVelocityOp seeds
// kWorldTransform/kSpatialVelocity (x_world_parent/v_parent for a root
// joint); PropagateInertiaOp seeds kArticulatedInertia/
// kArticulatedBiasForce to zero (the accumulator += folds each root
// joint's contribution into, see its own Initialize below);
// PropagateAccelerationOp seeds kSpatialAcceleration (a_parent -- that's
// where gravity enters, as a fictitious base acceleration). Each pass's
// own Initialize runs once, at the base row, immediately before that
// pass's own Apply -- see RunPass in engine/op_invoker/algorithm_step.hpp.
//
// Wired into Step for the single-root case only. Still open: JointTopology
// has no notion of "how many reserved base rows" for a traversal to size
// itself to (that's separate from topology.Size(), which counts only real
// joints) -- a forest with multiple independently-seeded roots needs that
// first.

struct PropagateVelocityOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  PropagateVelocityOp(const Transform& x_world_base, const Velocity& v_base)
      : x_world_base_(x_world_base), v_base_(v_base) {}

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kTarget},
  };

  // Seeds the base row's world transform/velocity -- what a root joint
  // reads as x_world_parent/v_parent below.
  void Initialize(Transform* x_world_out, Velocity* v_out) const;

  static constexpr std::array<ArgData, 7> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kRigidBodyInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kParent},
      ArgData{FieldEnum::kFixedJointTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointPosition, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kParent},
  };
  static constexpr std::array<ArgData, 6> kOutputs = {
      ArgData{FieldEnum::kArticulatedInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kBiasAcceleration, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedBiasForce, ArgIndex::kTarget},
  };

  void operator()(
      const MotionSubspace& S,
      const Inertia& I,
      const Transform& x_world_parent,
      const Transform& x_tree,
      const Transform& x_joint,
      const Velocity& qd,
      const Velocity& v_parent,
      InertiaOperator<false>* I_A_out,
      Transform* x_up_out,
      Transform* x_world_out,
      Velocity* v_out,
      Acceleration* c_out,
      Force* p_out
  ) const;

 private:
  Transform x_world_base_;
  Velocity v_base_;
};
static_assert(
    engine::spec::OpLike<PropagateVelocityOp>,
    "PropagateVelocityOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<PropagateVelocityOp, ABAView>,
    "PropagateVelocityOp's operator() must line up with kInputs/kOutputs"
);
static_assert(
    engine::spec::OpHasInit<PropagateVelocityOp>,
    "PropagateVelocityOp must satisfy OpHasInit concept"
);

struct PropagateInertiaOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kArticulatedInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedBiasForce, ArgIndex::kTarget},
  };

  // Zeroes the base row's articulated-inertia/bias-force accumulator --
  // the value every root joint's own += (in operator() below) starts
  // from. Always exactly Zero(): unlike PropagateVelocityOp/
  // PropagateAccelerationOp's Initialize, there's no caller-configurable
  // state here.
  void Initialize(InertiaOperator<false>* I_A_base_out, Force* p_base_out)
      const;

  static constexpr std::array<ArgData, 7> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointActivationMask, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kBiasAcceleration, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointTorque, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedBiasForce, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 5> kOutputs = {
      ArgData{FieldEnum::kArticulatedInertia, ArgIndex::kParent},
      ArgData{FieldEnum::kUTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kDInvTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedBiasForce, ArgIndex::kParent},
      ArgData{FieldEnum::kJointBiasForce, ArgIndex::kTarget},
  };

  void operator()(
      const MotionSubspace& S,
      const Mat6Mask& mask,
      const Transform& x_up,
      const InertiaOperator<false>& I_A,
      const Acceleration& c,
      const Force& tau,
      const Force& p,
      InertiaOperator<false>* I_A_parent_out,
      InertiaOperator<false>* U_out,
      InertiaOperator<true>* D_inv_out,
      Force* p_parent_out,
      Force* u_out
  ) const;

 private:
  static inline const InertiaOperator<false> kIABase =
      InertiaOperator<false>::Zero();
  static inline const Force kPBase = Force::Zero();
};
static_assert(
    engine::spec::OpLike<PropagateInertiaOp>,
    "PropagateInertiaOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<PropagateInertiaOp, ABAView>,
    "PropagateInertiaOp's operator() must line up with kInputs/kOutputs"
);
static_assert(
    engine::spec::OpHasInit<PropagateInertiaOp>,
    "PropagateInertiaOp must satisfy OpHasInit concept"
);

struct PropagateAccelerationOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  explicit PropagateAccelerationOp(const Acceleration& a_base)
      : a_base_(a_base) {}

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kSpatialAcceleration, ArgIndex::kTarget},
  };

  // Seeds the base row's spatial acceleration -- what a root joint reads
  // as a_parent below; this is how gravity (or any other fictitious base
  // acceleration) enters the algorithm.
  void Initialize(Acceleration* a_base_out) const;

  static constexpr std::array<ArgData, 7> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kDInvTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kUTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kBiasAcceleration, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialAcceleration, ArgIndex::kParent},
      ArgData{FieldEnum::kJointBiasForce, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialAcceleration, ArgIndex::kTarget},
  };

  void operator()(
      const Matrix6x6& S,
      const InertiaOperator<true>& D_inv,
      const InertiaOperator<false>& U,
      const Transform& x_up,
      const Acceleration& c,
      const Acceleration& a_parent,
      const Force& u,
      Acceleration* qdd_out,
      Acceleration* a_out
  ) const;

 private:
  Acceleration a_base_;
};
static_assert(
    engine::spec::OpLike<PropagateAccelerationOp>,
    "PropagateAccelerationOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<PropagateAccelerationOp, ABAView>,
    "PropagateAccelerationOp's operator() must line up with kInputs/kOutputs"
);
static_assert(
    engine::spec::OpHasInit<PropagateAccelerationOp>,
    "PropagateAccelerationOp must satisfy OpHasInit concept"
);

// Zeroes the write half of kJointTorque (the one actuators accumulate into).
// Run by SwapTorqueStep right after the halves swap, so it clears what ABA
// read last tick.
struct ZeroJointTorqueOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointTorqueNext, ArgIndex::kTarget},
  };

  void operator()(Force* next_out) const { *next_out = Force::Zero(); }
};
static_assert(
    engine::spec::OpLike<ZeroJointTorqueOp>,
    "ZeroJointTorqueOp must satisfy OpLike concept"
);
static_assert(
    engine::spec::OpFitsViewLike<ZeroJointTorqueOp, ABAView>,
    "ZeroJointTorqueOp's operator() must line up with kInputs/kOutputs"
);

}  // namespace achilles::algorithms::aba
