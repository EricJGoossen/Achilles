// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// ABA's first pass, root to leaves: each body's transform from its parent, its
// world transform and spatial velocity, its bias acceleration and force, and
// its rigid inertia as the articulated inertia's start. Seeds the base row's
// x_world and v itself (Initialize), as each ABA pass seeds what it reads from
// a parent; only a single root row is seeded.
// Example: PropagateVelocityOp op(config.world_base_transform, v_base);
struct PropagateVelocityOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op seeding the base row with the base's pose and velocity.
  //
  // x_world_base: the base's world transform.
  // v_base: the base's spatial velocity.
  // Example: PropagateVelocityOp op(Transform::Identity(), Velocity::Zero());
  PropagateVelocityOp(const Transform& x_world_base, const Velocity& v_base)
      : x_world_base_(x_world_base), v_base_(v_base) {}

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kTarget},
  };

  // Seeds the base row: what a root joint reads as x_world_parent and v_parent.
  //
  // x_world_out: (out) the base row's world transform.
  // v_out: (out) the base row's spatial velocity.
  // Example: op.Initialize(&x_world_base, &v_base);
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

  // Computes one body's kinematics from its parent's.
  // Example: op(S, I, x_world_parent, x_tree, x_joint, qd, v_parent, ...);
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
  Transform x_world_base_;  // the base's world transform
  Velocity v_base_;         // the base's spatial velocity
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

// ABA's second pass, leaves to root: each body's U, D^-1 and u terms, folding
// its articulated inertia and bias force into its parent's. Seeds the base
// row's accumulators to zero.
// Example: Ops<OpWalk<PropagateInertiaOp, BackwardBatched>>{{}}
struct PropagateInertiaOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kArticulatedInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kArticulatedBiasForce, ArgIndex::kTarget},
  };

  // Zeroes the base row's accumulators, which every root joint adds into.
  //
  // I_A_base_out: (out) the base row's articulated inertia.
  // p_base_out: (out) the base row's bias force.
  // Example: op.Initialize(&I_A_base, &p_base);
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

  // Computes one body's terms and adds its contribution into its parent's.
  // Example: op(S, mask, x_up, I_A, c, tau, p, &I_A_parent, &U, &D_inv, ...);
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
  // The base row's zero accumulators.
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

// ABA's third pass, root to leaves: each joint's qdd and each body's spatial
// acceleration from its parent's. Seeds the base row's acceleration, which is
// where gravity enters, as a fictitious base acceleration.
// Example: PropagateAccelerationOp op(config.base_acceleration);
struct PropagateAccelerationOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op seeding the base row with `a_base`.
  //
  // a_base: the base's spatial acceleration (-gravity for a fixed base).
  // Example: PropagateAccelerationOp op(-gravity);
  explicit PropagateAccelerationOp(const Acceleration& a_base)
      : a_base_(a_base) {}

  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kSpatialAcceleration, ArgIndex::kTarget},
  };

  // Seeds the base row: what a root joint reads as a_parent.
  //
  // a_base_out: (out) the base row's spatial acceleration.
  // Example: op.Initialize(&a_base);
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

  // Computes one joint's qdd and its body's acceleration.
  // Example: op(S, D_inv, U, x_up, c, a_parent, u, &qdd, &a);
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
  Acceleration a_base_;  // the base's spatial acceleration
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

// Zeroes kJointTorque's write half, the one actuators accumulate into. Run by
// SwapTorqueStep right after the swap, clearing what ABA read last tick.
// Example: Ops<OpWalk<ZeroJointTorqueOp, LinearBatched>>{{}}
struct ZeroJointTorqueOp {
  using FieldEnum = ABAField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointTorqueNext, ArgIndex::kTarget},
  };

  // Zeroes the write half.
  // Example: op(&tau_next);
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
