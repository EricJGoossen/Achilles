// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The contact solver: its ops.

#pragma once

#include <array>

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/sim_types.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"

namespace achilles::algorithms::contact_solver {

// What every Op below shares: its field enum, and the ArgData/ArgIndex
// names its kInputs/kOutputs are spelled in.
// Example: struct GradientOp : SolverOp { ... };
struct SolverOp {
  using FieldEnum = ContactSolverField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;
};

// A whole-sim scalar as a GlobalTraversal Op reads/writes it: one plain
// value (see policy::indexing::GlobalIndexing). A batched Op reads the same
// field as a Scalar, splatted, and adds into it as a lane reduction.
using GlobalScalar = math::Scalar<ScalarOperationT>;

// ---------------------------------------------------------------------------
// Once per sim
// ---------------------------------------------------------------------------

// Once per sim: Omega_i, body i's acceleration per unit wrench at it (body
// frame), by the inverse articulated-inertia recursion over ABA's factors,
//   Omega_i = S D^-1 S^T + K^T X^T Omega_parent X K,  Omega_base = 0,
// K = 1 - U D^-1 S^T being the part the joint doesn't absorb. From it,
// MuJoCo's body_invweight0 (setInertia0) at the body's center of mass, and
// dof_invweight0, M^-1's diagonal D^-1 + G^T Omega_parent G, G = X U D^-1,
// with no M^-1 solve per body.
// Example: Ops<OpWalk<ComputeInverseInertiaOp, ForwardBatched>>{{}}
struct ComputeInverseInertiaOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kInverseInertia, ArgIndex::kTarget},
  };
  // Seeds the base row: Omega_base = 0.
  //
  // omega_base_out: (out) the base row's Omega.
  // Example: op.Initialize(&omega_base);
  void Initialize(Matrix6x6* omega_base_out) const;

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kUTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kDInvTerm, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kRigidBodyInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kInverseInertia, ArgIndex::kParent},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kInverseInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kInvWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kDofInvWeight, ArgIndex::kTarget},
  };
  // Computes one body's Omega and both inverse weights.
  // Example: op(S, U, D_inv, x_up, I, omega_parent, &omega, &invweight, ...);
  void operator()(
      const MotionSubspace& S,
      const InertiaOperator<false>& U,
      const InertiaOperator<true>& D_inv,
      const Transform& x_up,
      const Inertia& I,
      const Matrix6x6& omega_parent,
      Matrix6x6* omega_out,
      InvWeight* invweight_out,
      JointCoordinates* dof_invweight_out
  ) const;
};
static_assert(engine::spec::OpLike<ComputeInverseInertiaOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ComputeInverseInertiaOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<ComputeInverseInertiaOp>);

// trace(M), the scale MuJoCo's tolerance is relative to (meaninertia, from
// mj_setConst): M's diagonal block for joint i is S^T I_c S, I_c the
// composite inertia of i's subtree. This seeds I_c = I on every row and
// zeroes the trace the CompositeInertiaOp pass after it sums into.
// Example: Ops<OpWalk<SeedCompositeInertiaOp, LinearBatched>>{{}}
struct SeedCompositeInertiaOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kInertiaTrace, ArgIndex::kTarget},
  };
  // Zeroes the trace.
  //
  // trace_out: (out) the sum's starting value.
  // Example: op.Initialize(&trace);
  void Initialize(GlobalScalar* trace_out) const {
    *trace_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kRigidBodyInertia, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kCompositeInertia, ArgIndex::kTarget},
  };
  // Writes one body's own inertia.
  // Example: op(I, &I_c);
  void operator()(const Inertia& I, InertiaOperator<false>* I_c_out) const {
    *I_c_out = I.AsArticulated();
  }
};
static_assert(engine::spec::OpLike<SeedCompositeInertiaOp>);
static_assert(engine::spec::
                  OpFitsViewLike<SeedCompositeInertiaOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<SeedCompositeInertiaOp>);

// The composite inertias, backward (CRBA's): I_c of the parent += x_up I_c,
// and trace(M) += the diagonal of S^T I_c S. A DOF the joint doesn't have
// has a zero column of S, so it adds nothing.
// Example: Ops<OpWalk<CompositeInertiaOp, BackwardBatched>>{{}}
struct CompositeInertiaOp : SolverOp {
  // The base row is every root's parent: zeroed, so what the roots pass
  // up into it stays bounded (nothing reads it).
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kCompositeInertia, ArgIndex::kTarget},
  };
  // Zeroes the base row's inertia.
  //
  // base_out: (out) the base row's inertia.
  // Example: op.Initialize(&base);
  void Initialize(InertiaOperator<false>* base_out) const {
    *base_out = InertiaOperator<false>::Zero();
  }

  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kCompositeInertia, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kInertiaTrace, ArgIndex::kTarget},
      ArgData{FieldEnum::kCompositeInertia, ArgIndex::kParent},
  };
  // Adds one body's share of trace(M), and passes its composite inertia up.
  // Example: op(S, x_up, I_c, &trace, &I_c_parent);
  void operator()(
      const MotionSubspace& S,
      const Transform& x_up,
      const InertiaOperator<false>& I_c,
      Scalar* trace_out,
      InertiaOperator<false>* I_c_parent_out
  ) const;
};
static_assert(engine::spec::OpLike<CompositeInertiaOp>);
static_assert(engine::spec::
                  OpFitsViewLike<CompositeInertiaOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<CompositeInertiaOp>);

// MuJoCo's scale for its tolerance tests, 1 / (meaninertia nv) =
// 1 / trace(M).
// Example: Ops<OpWalk<ImprovementScaleOp, Global>>{{}}
struct ImprovementScaleOp : SolverOp {
  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kInertiaTrace, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kImprovementScale, ArgIndex::kTarget},
  };
  // Inverts the trace.
  // Example: op(trace, &scale);
  void operator()(const GlobalScalar& trace, GlobalScalar* scale_out) const;
};
static_assert(engine::spec::OpLike<ImprovementScaleOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ImprovementScaleOp, ContactSolverView>);

// ---------------------------------------------------------------------------
// Mass-matrix operators (zero velocity, no gravity: the base doesn't move)
// ---------------------------------------------------------------------------

// M x, forward half (RNEA): body accelerations a = x_up^-1 a_parent + S x of
// the joint-space vector in field Joint, and each body's own I a, which
// ApplyInertiaBackwardOp then accumulates down the tree. The accelerations
// are also exactly the body motion J x reads (ProjectSearchOp).
// Example: OpWalk<ApplyInertiaForwardOp<ContactSolverField::kSearch>, Fwd>
template <ContactSolverField Joint>
struct ApplyInertiaForwardOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kTarget},
  };
  // Seeds the base row's acceleration with zero: the base doesn't move.
  //
  // a_base_out: (out) the base row's acceleration.
  // Example: op.Initialize(&a_base);
  void Initialize(Acceleration* a_base_out) const {
    *a_base_out = Acceleration::Zero();
  }

  static constexpr std::array<ArgData, 5> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kRigidBodyInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{Joint, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kParent},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
  };
  // Computes one body's acceleration and its I a.
  // Example: op(S, I, x_up, x, a_parent, &a, &f);
  void operator()(
      const MotionSubspace& S,
      const Inertia& I,
      const Transform& x_up,
      const Acceleration& x,
      const Acceleration& a_parent,
      Acceleration* a_out,
      Force* f_out
  ) const {
    Acceleration a = x_up.Inverse().Apply(a_parent) + S * x;
    *a_out = a;
    *f_out = I.AsArticulated().Apply(a);
  }
};
static_assert(engine::spec::OpLike<
              ApplyInertiaForwardOp<ContactSolverField::kSearch>>);
static_assert(engine::spec::OpFitsViewLike<
              ApplyInertiaForwardOp<ContactSolverField::kSearch>,
              ContactSolverView>);
static_assert(engine::spec::OpHasInit<
              ApplyInertiaForwardOp<ContactSolverField::kSearch>>);

// M x, backward half: (M x)_i = S^T f_i, f_i being body i's own I a plus
// everything its children passed up, which it passes on to its parent in
// turn.
// Example: Ops<OpWalk<ApplyInertiaBackwardOp, BackwardBatched>>{{}}
struct ApplyInertiaBackwardOp : SolverOp {
  // The base row is every root's parent: zeroed, so what the roots pass
  // up into it stays bounded (nothing reads it).
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
  };
  // Zeroes the base row's force.
  //
  // base_out: (out) the base row's force.
  // Example: op.Initialize(&base);
  void Initialize(Force* base_out) const { *base_out = Force::Zero(); }

  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kParent},
  };
  // Writes the joint's (M x) and passes the body force up.
  // Example: op(S, x_up, f, &m_search, &f_parent);
  void operator()(
      const MotionSubspace& S,
      const Transform& x_up,
      const Force& f,
      Force* m_search_out,
      Force* f_parent_out
  ) const {
    *m_search_out = S.Transpose() * f;
    *f_parent_out += x_up.Apply(f);
  }
};
static_assert(engine::spec::OpLike<ApplyInertiaBackwardOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ApplyInertiaBackwardOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<ApplyInertiaBackwardOp>);

// M^-1 grad, backward half (ABA's PropagateInertiaOp at zero velocity):
// u = grad - S^T p, and the parent's bias p += x_up (p + U D^-1 u), p
// starting from zero (StepJointOp clears it). Over ABA's factors (kUTerm,
// kDInvTerm) it's M^-1; over Newton's (kHessianU, kHessianDInv), H^-1.
// Example: Ops<OpWalk<InverseInertiaBackwardOp<>, BackwardBatched>>{{}}
template <
    ContactSolverField UField = ContactSolverField::kUTerm,
    ContactSolverField DInvField = ContactSolverField::kDInvTerm>
struct InverseInertiaBackwardOp : SolverOp {
  // The base row is every root's parent: zeroed, so what the roots pass
  // up into it stays bounded (nothing reads it).
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kInverseBiasForce, ArgIndex::kTarget},
  };
  // Zeroes the base row's bias.
  //
  // base_out: (out) the base row's force.
  // Example: op.Initialize(&base);
  void Initialize(Force* base_out) const { *base_out = Force::Zero(); }

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{UField, ArgIndex::kTarget},
      ArgData{DInvField, ArgIndex::kTarget},
      ArgData{FieldEnum::kGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kInverseBiasForce, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kInverseJointForce, ArgIndex::kTarget},
      ArgData{FieldEnum::kInverseBiasForce, ArgIndex::kParent},
  };
  // Writes the joint's u and passes the bias up.
  // Example: op(S, x_up, U, D_inv, grad, p, &u, &p_parent);
  void operator()(
      const MotionSubspace& S,
      const Transform& x_up,
      const InertiaOperator<false>& U,
      const InertiaOperator<true>& D_inv,
      const Force& grad,
      const Force& p,
      Force* u_out,
      Force* p_parent_out
  ) const {
    Force u = grad - S.Transpose() * p;
    *u_out = u;
    *p_parent_out += x_up.Apply(p + (U.AsMatrix() * D_inv.AsMatrix()) * u);
  }
};
static_assert(engine::spec::OpLike<InverseInertiaBackwardOp<>>);
static_assert(engine::spec::OpFitsViewLike<
              InverseInertiaBackwardOp<>,
              ContactSolverView>);
static_assert(engine::spec::OpHasInit<InverseInertiaBackwardOp<>>);

// M^-1 grad, forward half (ABA's PropagateAccelerationOp at zero
// velocity): Mgrad = D^-1 (u - U^T a_pre), a = a_pre + S Mgrad. Over the same
// factors as the InverseInertiaBackwardOp before it.
// Example: Ops<OpWalk<InverseInertiaForwardOp<>, ForwardBatched>>{{}}
template <
    ContactSolverField UField = ContactSolverField::kUTerm,
    ContactSolverField DInvField = ContactSolverField::kDInvTerm>
struct InverseInertiaForwardOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kTarget},
  };
  // Seeds the base row's acceleration with zero.
  //
  // a_base_out: (out) the base row's acceleration.
  // Example: op.Initialize(&a_base);
  void Initialize(Acceleration* a_base_out) const {
    *a_base_out = Acceleration::Zero();
  }

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{UField, ArgIndex::kTarget},
      ArgData{DInvField, ArgIndex::kTarget},
      ArgData{FieldEnum::kInverseJointForce, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kParent},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kTarget},
  };
  // Writes the joint's M^-1 grad and its body's acceleration.
  // Example: op(S, x_up, U, D_inv, u, a_parent, &m_grad, &a);
  void operator()(
      const MotionSubspace& S,
      const Transform& x_up,
      const InertiaOperator<false>& U,
      const InertiaOperator<true>& D_inv,
      const Force& u,
      const Acceleration& a_parent,
      Acceleration* m_grad_out,
      Acceleration* a_out
  ) const {
    Acceleration a_pre = x_up.Inverse().Apply(a_parent);
    Acceleration m_grad = D_inv.Apply(u - U.Transpose().Apply(a_pre));
    *m_grad_out = m_grad;
    *a_out = a_pre + S * m_grad;
  }
};
static_assert(engine::spec::OpLike<InverseInertiaForwardOp<>>);
static_assert(engine::spec::
                  OpFitsViewLike<InverseInertiaForwardOp<>, ContactSolverView>);
static_assert(engine::spec::OpHasInit<InverseInertiaForwardOp<>>);

// J^T f, backward: each body's own contact wrench (both sides of every
// pair it's in, summed in world by ContactForceOp) moved into its own
// frame, plus whatever its children passed up; (J^T f)_i = S^T of that,
// passed on to the parent. Body forces start from zero (StepJointOp).
// Example: Ops<OpWalk<ConstraintForceOp, BackwardBatched>>{{}}
struct ConstraintForceOp : SolverOp {
  // The base row is every root's parent: zeroed, so what the roots pass
  // up into it stays bounded (nothing reads it).
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
  };
  // Zeroes the base row's force.
  //
  // base_out: (out) the base row's force.
  // Example: op.Initialize(&base);
  void Initialize(Force* base_out) const { *base_out = Force::Zero(); }

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyWrenchTarget, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyWrenchSource, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kConstraintForce, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kParent},
  };
  // Writes the joint's J^T f and passes the body force up.
  // Example: op(S, x_up, x_world, wrench_target, wrench_source, ...);
  void operator()(
      const MotionSubspace& S,
      const Transform& x_up,
      const Transform& x_world,
      const Force& wrench_target,
      const Force& wrench_source,
      const Force& f_children,
      Force* constraint_force_out,
      Force* f_parent_out
  ) const {
    Force f =
        f_children + x_world.Inverse().Apply(wrench_target + wrench_source);
    *constraint_force_out = S.Transpose() * f;
    *f_parent_out += x_up.Apply(f);
  }
};
static_assert(engine::spec::OpLike<ConstraintForceOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ConstraintForceOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<ConstraintForceOp>);

// ---------------------------------------------------------------------------
// Newton's Hessian, H = M + J^T D J, factored like M
// ---------------------------------------------------------------------------
//
// H is never formed: it's M with each body's own active rows' stiffness
// K_b = sum D w w^T added to its inertia, and each active limit row's D added
// to its DOF, so H^-1 y is M^-1 y's tree passes over factors of those
// inertias. That is exact when every contact is against a body outside the
// tree, like the ground; between two moving bodies the cross terms are
// dropped, which keeps H positive definite and the step a descent direction.
// H is factored once a tick, after the warmstart.

// Zeroes the stiffness sums ContactStiffnessOp adds into.
// Example: Ops<OpWalk<ClearStiffnessOp, LinearBatched>>{{}}
struct ClearStiffnessOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kBodyStiffnessTarget, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyStiffnessSource, ArgIndex::kTarget},
  };
  // Zeroes one body's two sums.
  // Example: op(&target, &source);
  void operator()(
      InertiaOperator<false>* target_out, InertiaOperator<false>* source_out
  ) const {
    *target_out = InertiaOperator<false>::Zero();
    *source_out = InertiaOperator<false>::Zero();
  }
};
static_assert(engine::spec::OpLike<ClearStiffnessOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ClearStiffnessOp, ContactSolverView>);

// Each active contact row's D w w^T, added onto both of its pair's bodies
// (world): w = (p x e, e) is the row's world wrench direction at its point
// p along edge e, so the row's J on either body is w^T of that body's
// world motion, and its J^T D J block on that body is D w w^T. A row is
// active while its residual is negative (mj_constraintUpdate's QUADRATIC
// state); inactive rows have D = 0 or a non-negative residual and add
// nothing. The cross terms between the two bodies are dropped.
// Example: Ops<OpWalk<ContactStiffnessOp, PairBatched>>{{}}
struct ContactStiffnessOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kRowResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kEdgeDirections, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowPoint, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kBodyStiffnessTarget, ArgIndex::kPartner},
      ArgData{FieldEnum::kBodyStiffnessSource, ArgIndex::kSource},
  };
  // Adds one lane group of pairs' stiffness onto both bodies.
  // Example: op(residual, weight, edges, point, &target, &source);
  void operator()(
      const ContactRows& residual,
      const ContactRows& weight,
      const EdgeDirections& edges,
      const math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>& point,
      InertiaOperator<false>* stiffness_target_out,
      InertiaOperator<false>* stiffness_source_out
  ) const;
};
static_assert(engine::spec::OpLike<ContactStiffnessOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ContactStiffnessOp, ContactSolverView>);

// Each body's Hessian inertia before its subtree's: I_H = I + K_b, K_b the
// body's contact stiffness moved from world into its own frame.
// Example: Ops<OpWalk<SeedHessianOp, LinearBatched>>{{}}
struct SeedHessianOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kRigidBodyInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyStiffnessTarget, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyStiffnessSource, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kHessianInertia, ArgIndex::kTarget},
  };
  // Writes one body's I + K_b.
  // Example: op(I, x_world, target, source, &I_H);
  void operator()(
      const Inertia& I,
      const Transform& x_world,
      const InertiaOperator<false>& stiffness_target,
      const InertiaOperator<false>& stiffness_source,
      InertiaOperator<false>* I_H_out
  ) const {
    InertiaOperator<false> stiffness_world =
        stiffness_target + stiffness_source;
    *I_H_out = x_world.Inverse().Apply(stiffness_world) + I;
  }
};
static_assert(engine::spec::OpLike<SeedHessianOp>);
static_assert(engine::spec::OpFitsViewLike<SeedHessianOp, ContactSolverView>);

// H's factors, backward (ABA's PropagateInertiaOp at zero velocity, over
// I_H): U_H = I_H S, D_H = S^T U_H plus each active limit row's D on its
// own DOF (J = side e_k, so J^T D J = D e_k e_k^T), D_H^-1 over the joint's
// DOFs, and the parent's I_H += x_up (I_H - U_H D_H^-1 U_H^T).
// Example: Ops<OpWalk<FactorHessianOp, BackwardBatched>>{{}}
struct FactorHessianOp : SolverOp {
  // The base row is every root's parent: zeroed, so what the roots pass
  // up into it stays bounded (nothing reads it).
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kHessianInertia, ArgIndex::kTarget},
  };
  // Zeroes the base row's inertia.
  //
  // base_out: (out) the base row's inertia.
  // Example: op.Initialize(&base);
  void Initialize(InertiaOperator<false>* base_out) const {
    *base_out = InertiaOperator<false>::Zero();
  }

  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kJointSubspace, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointActivationMask, ArgIndex::kTarget},
      ArgData{FieldEnum::kParentToBodyTransform, ArgIndex::kTarget},
      ArgData{FieldEnum::kHessianInertia, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitResidual, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kHessianInertia, ArgIndex::kParent},
      ArgData{FieldEnum::kHessianU, ArgIndex::kTarget},
      ArgData{FieldEnum::kHessianDInv, ArgIndex::kTarget},
  };
  // Factors one joint and passes the rest of its I_H up.
  // Example: op(S, mask, x_up, I_H, weight, residual, &I_H_parent, &U, &D_inv);
  void operator()(
      const MotionSubspace& S,
      const Mat6Mask& mask,
      const Transform& x_up,
      const InertiaOperator<false>& I_H,
      const JointCoordinates& limit_weight,
      const JointCoordinates& limit_residual,
      InertiaOperator<false>* I_H_parent_out,
      InertiaOperator<false>* U_out,
      InertiaOperator<true>* D_inv_out
  ) const;
};
static_assert(engine::spec::OpLike<FactorHessianOp>);
static_assert(engine::spec::OpFitsViewLike<FactorHessianOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<FactorHessianOp>);

// ---------------------------------------------------------------------------
// Contact rows
// ---------------------------------------------------------------------------

// Everything per contact row that holds for the whole solve
// (mj_instantiateContact, mj_makeImpedance, mj_referenceConstraint): the
// pair's mu, solref and solimp; the pyramid edges n +- mu t1, n +- mu t2;
// per slot r = distance - margin and the impedance d(r); per row aref, R, D
// = 1 / R, and the starting residual J qacc_smooth - aref. A row is active
// while its slot is and r < 0; an inactive row gets D = 0 and zeros, so no
// non-contact lane reaches a sum.
// Example: Ops<OpWalk<SetupRowsOp, PairBatched>>{SetupRowsOp(dt)}
struct SetupRowsOp : SolverOp {
  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: SetupRowsOp op(0.002F);
  explicit SetupRowsOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 20> kInputs = {
      ArgData{FieldEnum::kContactNormal, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactDistance, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactPoint, ArgIndex::kTarget},
      ArgData{FieldEnum::kContactActive, ArgIndex::kTarget},
      ArgData{FieldEnum::kCollisionMargin, ArgIndex::kPartner},
      ArgData{FieldEnum::kCollisionMargin, ArgIndex::kSource},
      ArgData{FieldEnum::kContactFriction, ArgIndex::kPartner},
      ArgData{FieldEnum::kContactFriction, ArgIndex::kSource},
      ArgData{FieldEnum::kContactSolref, ArgIndex::kPartner},
      ArgData{FieldEnum::kContactSolref, ArgIndex::kSource},
      ArgData{FieldEnum::kContactSolimp, ArgIndex::kPartner},
      ArgData{FieldEnum::kContactSolimp, ArgIndex::kSource},
      ArgData{FieldEnum::kInvWeight, ArgIndex::kPartner},
      ArgData{FieldEnum::kInvWeight, ArgIndex::kSource},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kPartner},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kSource},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kPartner},
      ArgData{FieldEnum::kSpatialVelocity, ArgIndex::kSource},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kPartner},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kSource},
  };
  static constexpr std::array<ArgData, 5> kOutputs = {
      ArgData{FieldEnum::kEdgeDirections, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowPoint, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowReference, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowResidual, ArgIndex::kTarget},
  };
  // Sets up every row of one lane group of pairs.
  // Example: op(normal, distance, point, active, margin_t, margin_s, ...);
  void operator()(
      const Vector3& normal,
      const math::Matrix<MathematicalT, kSweptBoxContactSlots, 1>& distance,
      const math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>& point,
      const ContactActiveMask& active,
      const Scalar& margin_target,
      const Scalar& margin_source,
      const Scalar& friction_target,
      const Scalar& friction_source,
      const Solref& solref_target,
      const Solref& solref_source,
      const Solimp& solimp_target,
      const Solimp& solimp_source,
      const InvWeight& invweight_target,
      const InvWeight& invweight_source,
      const Transform& x_target,
      const Transform& x_source,
      const Velocity& v_target,
      const Velocity& v_source,
      const Acceleration& a_target,
      const Acceleration& a_source,
      EdgeDirections* edges_out,
      math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>* point_out,
      ContactRows* reference_out,
      ContactRows* weight_out,
      ContactRows* residual_out
  ) const;

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(engine::spec::OpLike<SetupRowsOp>);
static_assert(engine::spec::OpFitsViewLike<SetupRowsOp, ContactSolverView>);

// J search per row: the relative acceleration of the two bodies' points at
// each slot, along each edge, read off the body accelerations
// ApplyInertiaForwardOp<kSearch> just left.
// Example: Ops<OpWalk<ProjectSearchOp, PairBatched>>{{}}
struct ProjectSearchOp : SolverOp {
  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kEdgeDirections, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowPoint, ArgIndex::kTarget},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kPartner},
      ArgData{FieldEnum::kWorldTransform, ArgIndex::kSource},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kPartner},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kSource},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kRowSearch, ArgIndex::kTarget},
  };
  // Writes every row's J search.
  // Example: op(edges, point, x_target, x_source, a_target, a_source, &s);
  void operator()(
      const EdgeDirections& edges,
      const math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>& point,
      const Transform& x_target,
      const Transform& x_source,
      const Acceleration& a_target,
      const Acceleration& a_source,
      ContactRows* search_out
  ) const;
};
static_assert(engine::spec::OpLike<ProjectSearchOp>);
static_assert(engine::spec::OpFitsViewLike<ProjectSearchOp, ContactSolverView>);

// Steps the residual to this iteration's alpha (J qacc - aref, after
// StepJointOp's qacc += alpha search), then each row's force
// f = -D (J qacc - aref) while that's negative (mj_constraintUpdate's
// QUADRATIC state), and the pair's resulting world wrench: + on the target,
// - on the source, each a sum of f e at its slot's point. The target's adds
// up lane for lane; the source's is a reduction into its one row.
// Example: Ops<OpWalk<ContactForceOp, PairBatched>>{{}}
struct ContactForceOp : SolverOp {
  static constexpr std::array<ArgData, 5> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kEdgeDirections, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowPoint, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kRowResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyWrenchTarget, ArgIndex::kPartner},
      ArgData{FieldEnum::kBodyWrenchSource, ArgIndex::kSource},
  };
  // Steps the residuals and writes both bodies' contact wrenches.
  // Example: op(alpha, search, weight, edges, point, &residual, ...);
  void operator()(
      const Scalar& alpha,
      const ContactRows& search,
      const ContactRows& weight,
      const EdgeDirections& edges,
      const math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>& point,
      ContactRows* residual_out,
      Force* wrench_target_out,
      Force* wrench_source_out
  ) const;
};
static_assert(engine::spec::OpLike<ContactForceOp>);
static_assert(engine::spec::OpFitsViewLike<ContactForceOp, ContactSolverView>);

// The rows' cost at qacc_smooth (the residual as set up) and at the
// warmstart (the residual plus J (qacc_warm - qacc_smooth)), summed into
// two whole-sim scalars for ChooseWarmstartOp.
// Example: Ops<OpWalk<WarmstartCostOp, PairBatched>>{{}}
struct WarmstartCostOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kRowCostSmooth, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCostWarm, ArgIndex::kTarget},
  };
  // Zeroes both cost sums.
  //
  // smooth_out: (out) the rows' cost at qacc_smooth, zeroed.
  // warm_out: (out) the rows' cost at the warmstart, zeroed.
  // Example: op.Initialize(&smooth, &warm);
  void Initialize(GlobalScalar* smooth_out, GlobalScalar* warm_out) const {
    *smooth_out = GlobalScalar(0.0F);
    *warm_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kRowResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowWeight, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kRowCostSmooth, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCostWarm, ArgIndex::kTarget},
  };
  // Adds the rows' two costs into the sums.
  // Example: op(residual, search, weight, &smooth, &warm);
  void operator()(
      const ContactRows& residual,
      const ContactRows& search,
      const ContactRows& weight,
      Scalar* smooth_out,
      Scalar* warm_out
  ) const;
};
static_assert(engine::spec::OpLike<WarmstartCostOp>);
static_assert(engine::spec::OpFitsViewLike<WarmstartCostOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<WarmstartCostOp>);

// The rows' slope and curvature of the cost along the search direction at
// the current alpha, PrimalEval's: sum over rows with
// x = residual + alpha (J search) < 0 of D x (J search) and
// D (J search)^2.
// Example: Ops<OpWalk<LineSearchRowsOp, PairBatched>>{{}}
struct LineSearchRowsOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kRowSlope, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCurvature, ArgIndex::kTarget},
  };
  // Zeroes the slope and curvature sums.
  //
  // slope_out: (out) the rows' slope, zeroed.
  // curvature_out: (out) the rows' curvature, zeroed.
  // Example: op.Initialize(&slope, &curvature);
  void Initialize(GlobalScalar* slope_out, GlobalScalar* curvature_out) const {
    *slope_out = GlobalScalar(0.0F);
    *curvature_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowWeight, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kRowSlope, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCurvature, ArgIndex::kTarget},
  };
  // Adds the rows' slope and curvature into the sums.
  // Example: op(alpha, residual, search, weight, &slope, &curvature);
  void operator()(
      const Scalar& alpha,
      const ContactRows& residual,
      const ContactRows& search,
      const ContactRows& weight,
      Scalar* slope_out,
      Scalar* curvature_out
  ) const;
};
static_assert(engine::spec::OpLike<LineSearchRowsOp>);
static_assert(engine::spec::
                  OpFitsViewLike<LineSearchRowsOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<LineSearchRowsOp>);

// ---------------------------------------------------------------------------
// Joint-limit rows
// ---------------------------------------------------------------------------
//
// The contact rows' Ops above, for a joint's limit rows: J = side e_k reads
// and writes the joint's own DOF k, so each is a per-joint linear pass and
// adds into the same kConstraintForce and whole-sim sums the contact rows
// do -- each runs after its contact counterpart, which starts those sums.

// Everything per limit row that holds for the whole solve
// (mj_instantiateLimit, mj_makeImpedance, mj_referenceConstraint): the
// joint's solref/solimp (unset values read as MuJoCo's defaults), and per
// DOF, r = distance - margin, the impedance d(r), aref = -B (J v) - K d r,
// R = (1 - d) / d dof_invweight0 and D = 1 / R, and the residual
// J qacc_smooth - aref. An inactive row gets D = 0 and a zero residual.
// Example: Ops<OpWalk<SetupLimitRowsOp, LinearBatched>>{SetupLimitRowsOp(dt)}
struct SetupLimitRowsOp : SolverOp {
  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: SetupLimitRowsOp op(0.002F);
  explicit SetupLimitRowsOp(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, 9> kInputs = {
      ArgData{FieldEnum::kLimitDistance, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSide, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitActive, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointLimitMargin, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointLimitSolref, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointLimitSolimp, ArgIndex::kTarget},
      ArgData{FieldEnum::kDofInvWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kJointVelocity, ArgIndex::kTarget},
      ArgData{FieldEnum::kQaccSmooth, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kLimitWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitResidual, ArgIndex::kTarget},
  };
  // Sets up every limit row of one joint.
  // Example: op(distance, side, active, margin, solref, solimp, ...);
  void operator()(
      const JointCoordinates& distance,
      const JointCoordinates& side,
      const Mat6Mask& active,
      const Scalar& margin,
      const Solref& solref,
      const Solimp& solimp,
      const JointCoordinates& dof_invweight,
      const Velocity& qd,
      const Acceleration& qacc_smooth,
      JointCoordinates* weight_out,
      JointCoordinates* residual_out
  ) const;

 private:
  ScalarOperationT dt_;  // the tick, in s
};
static_assert(engine::spec::OpLike<SetupLimitRowsOp>);
static_assert(engine::spec::
                  OpFitsViewLike<SetupLimitRowsOp, ContactSolverView>);

// J search per limit row: side search_k.
// Example: Ops<OpWalk<ProjectLimitSearchOp, LinearBatched>>{{}}
struct ProjectLimitSearchOp : SolverOp {
  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kLimitSide, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kLimitSearch, ArgIndex::kTarget},
  };
  // Writes every limit row's J search.
  // Example: op(side, search, &search);
  void operator()(
      const JointCoordinates& side,
      const Acceleration& search,
      JointCoordinates* search_out
  ) const {
    for (std::size_t k = 0; k < 6; ++k) {
      (*search_out)[k] = side[k] * search[k];
    }
  }
};
static_assert(engine::spec::OpLike<ProjectLimitSearchOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ProjectLimitSearchOp, ContactSolverView>);

// ContactForceOp's limit half: steps each row's residual to alpha, its
// force f = -D (J qacc - aref) while that's negative, and J^T f = side f
// added onto the joint's own DOF of kConstraintForce -- so it runs after
// ConstraintForceOp, which sets kConstraintForce from the contacts.
// Example: Ops<OpWalk<LimitForceOp, LinearBatched>>{{}}
struct LimitForceOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitWeight, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSide, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kLimitResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kConstraintForce, ArgIndex::kTarget},
  };
  // Steps the limit residuals and adds their J^T f.
  // Example: op(alpha, search, weight, side, &residual, &constraint_force);
  void operator()(
      const Scalar& alpha,
      const JointCoordinates& search,
      const JointCoordinates& weight,
      const JointCoordinates& side,
      JointCoordinates* residual_out,
      Force* constraint_force_out
  ) const;
};
static_assert(engine::spec::OpLike<LimitForceOp>);
static_assert(engine::spec::OpFitsViewLike<LimitForceOp, ContactSolverView>);

// WarmstartCostOp's limit half, added into the same two sums.
// Example: Ops<OpWalk<WarmstartLimitCostOp, LinearBatched>>{{}}
struct WarmstartLimitCostOp : SolverOp {
  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kLimitResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitWeight, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kRowCostSmooth, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCostWarm, ArgIndex::kTarget},
  };
  // Adds the limit rows' two costs into the sums.
  // Example: op(residual, search, weight, &smooth, &warm);
  void operator()(
      const JointCoordinates& residual,
      const JointCoordinates& search,
      const JointCoordinates& weight,
      Scalar* smooth_out,
      Scalar* warm_out
  ) const;
};
static_assert(engine::spec::OpLike<WarmstartLimitCostOp>);
static_assert(engine::spec::
                  OpFitsViewLike<WarmstartLimitCostOp, ContactSolverView>);

// LineSearchRowsOp's limit half, added into the same two sums.
// Example: Ops<OpWalk<LineSearchLimitsOp, LinearBatched>>{{}}
struct LineSearchLimitsOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitResidual, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kLimitWeight, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kRowSlope, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCurvature, ArgIndex::kTarget},
  };
  // Adds the limit rows' slope and curvature into the sums.
  // Example: op(alpha, residual, search, weight, &slope, &curvature);
  void operator()(
      const Scalar& alpha,
      const JointCoordinates& residual,
      const JointCoordinates& search,
      const JointCoordinates& weight,
      Scalar* slope_out,
      Scalar* curvature_out
  ) const;
};
static_assert(engine::spec::OpLike<LineSearchLimitsOp>);
static_assert(engine::spec::
                  OpFitsViewLike<LineSearchLimitsOp, ContactSolverView>);

// ---------------------------------------------------------------------------
// Joint-space vector updates
// ---------------------------------------------------------------------------

// Starts the solve at qacc_smooth (ABA's qdd), with the previous tick's
// constrained qacc kept as the warmstart direction: search = qacc_warm -
// qacc_smooth, qacc = qacc_smooth, M (qacc - qacc_smooth) = 0.
// Example: Ops<OpWalk<BeginSolveOp, LinearBatched>>{{}}
struct BeginSolveOp : SolverOp {
  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 4> kOutputs = {
      ArgData{FieldEnum::kQaccSmooth, ArgIndex::kTarget},
      ArgData{FieldEnum::kQacc, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kMa, ArgIndex::kTarget},
  };
  // Starts the joint's solve state.
  // Example: op(qdd, &qacc_smooth, &qacc, &search, &ma);
  void operator()(
      const Acceleration& qdd,
      Acceleration* qacc_smooth_out,
      Acceleration* qacc_out,
      Acceleration* search_out,
      Force* ma_out
  ) const {
    *qacc_smooth_out = qdd;
    *search_out = *qacc_out - qdd;
    *qacc_out = qdd;
    *ma_out = Force::Zero();
  }
};
static_assert(engine::spec::OpLike<BeginSolveOp>);
static_assert(engine::spec::OpFitsViewLike<BeginSolveOp, ContactSolverView>);

// qacc += alpha search, M (qacc - qacc_smooth) += alpha M search -- and
// clears the body accumulators the rest of the iteration adds into.
// Example: Ops<OpWalk<StepJointOp, LinearBatched>>{{}}
struct StepJointOp : SolverOp {
  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kMSearch, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 6> kOutputs = {
      ArgData{FieldEnum::kQacc, ArgIndex::kTarget},
      ArgData{FieldEnum::kMa, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyWrenchTarget, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyWrenchSource, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyForce, ArgIndex::kTarget},
      ArgData{FieldEnum::kInverseBiasForce, ArgIndex::kTarget},
  };
  // Steps qacc and Ma, and clears the body accumulators.
  // Example: op(alpha, search, m_search, &qacc, &ma, &wrench_target, ...);
  void operator()(
      const Scalar& alpha,
      const Acceleration& search,
      const Force& m_search,
      Acceleration* qacc_out,
      Force* ma_out,
      Force* wrench_target_out,
      Force* wrench_source_out,
      Force* f_out,
      Force* p_out
  ) const {
    *qacc_out += search * alpha.Value();
    *ma_out += m_search * alpha.Value();
    *wrench_target_out = Force::Zero();
    *wrench_source_out = Force::Zero();
    *f_out = Force::Zero();
    *p_out = Force::Zero();
  }
};
static_assert(engine::spec::OpLike<StepJointOp>);
static_assert(engine::spec::OpFitsViewLike<StepJointOp, ContactSolverView>);

// a += alpha (body motion of search): keeps every body's acceleration in
// step with qacc with no tree pass of its own. Body acceleration is linear in
// qdd, and qacc only moves by alpha search, whose body motion
// ApplyInertiaForwardOp<kSearch> just left in kBodyAcceleration. So the solve
// ends at the constrained qacc's body acceleration. Runs right after
// StepJointOp, before UpdateStep's passes reuse kBodyAcceleration.
// Example: Ops<OpWalk<StepBodyAccelerationOp, LinearBatched>>{{}}
struct StepBodyAccelerationOp : SolverOp {
  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kBodyAcceleration, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kSpatialAcceleration, ArgIndex::kTarget},
  };
  // Steps the body's acceleration.
  // Example: op(alpha, search_motion, &a);
  void operator()(
      const Scalar& alpha,
      const Acceleration& search_motion,
      Acceleration* a_out
  ) const {
    *a_out = *a_out + (search_motion * alpha.Value());
  }
};
static_assert(engine::spec::OpLike<StepBodyAccelerationOp>);
static_assert(engine::spec::
                  OpFitsViewLike<StepBodyAccelerationOp, ContactSolverView>);

// grad = M (qacc - qacc_smooth) - J^T f (mj_solPrimal's grad, Ma -
// qfrc_smooth - qfrc_constraint), keeping the previous grad and Mgrad for
// the conjugate update.
// Example: Ops<OpWalk<GradientOp, LinearBatched>>{{}}
struct GradientOp : SolverOp {
  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kMa, ArgIndex::kTarget},
      ArgData{FieldEnum::kConstraintForce, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradPrev, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgradPrev, ArgIndex::kTarget},
  };
  // Writes the gradient, keeping the previous one.
  // Example: op(ma, constraint_force, m_grad, &grad, &grad_prev, &m_grad_prev);
  void operator()(
      const Force& ma,
      const Force& constraint_force,
      const Acceleration& m_grad,
      Force* grad_out,
      Force* grad_prev_out,
      Acceleration* m_grad_prev_out
  ) const {
    *grad_prev_out = *grad_out;
    *grad_out = ma - constraint_force;
    *m_grad_prev_out = m_grad;
  }
};
static_assert(engine::spec::OpLike<GradientOp>);
static_assert(engine::spec::OpFitsViewLike<GradientOp, ContactSolverView>);

// search . M search and search . Ma, the Gauss part of the line search's
// quadratic (PrimalSearch's quadGauss).
// Example: Ops<OpWalk<GaussTermsOp, LinearBatched>>{{}}
struct GaussTermsOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 2> kInitOutputs = {
      ArgData{FieldEnum::kSearchMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMa, ArgIndex::kTarget},
  };
  // Zeroes both Gauss sums.
  //
  // s_m_s_out: (out) search . M search, zeroed.
  // s_ma_out: (out) search . Ma, zeroed.
  // Example: op.Initialize(&s_m_s, &s_ma);
  void Initialize(GlobalScalar* s_m_s_out, GlobalScalar* s_ma_out) const {
    *s_m_s_out = GlobalScalar(0.0F);
    *s_ma_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 3> kInputs = {
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kMa, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kSearchMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMa, ArgIndex::kTarget},
  };
  // Adds the joint's two Gauss terms into the sums.
  // Example: op(search, m_search, ma, &s_m_s, &s_ma);
  void operator()(
      const Acceleration& search,
      const Force& m_search,
      const Force& ma,
      Scalar* s_m_s_out,
      Scalar* s_ma_out
  ) const {
    *s_m_s_out += Scalar(search.AsVector6().Dot(m_search.AsVector6()));
    *s_ma_out += Scalar(search.AsVector6().Dot(ma.AsVector6()));
  }
};
static_assert(engine::spec::OpLike<GaussTermsOp>);
static_assert(engine::spec::OpFitsViewLike<GaussTermsOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<GaussTermsOp>);

// The dot products Hager-Zhang's beta is built from (mj_solPrimal's CG
// update), d being the search direction about to be replaced.
// Example: Ops<OpWalk<ConjugacyTermsOp, LinearBatched>>{{}}
struct ConjugacyTermsOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 6> kInitOutputs = {
      ArgData{FieldEnum::kSearchDotDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchDotGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchNormSq, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradNormSq, ArgIndex::kTarget},
  };
  // Zeroes every dot-product sum.
  //
  // d_y_out: (out) d . y, zeroed.
  // y_my_out: (out) y . My, zeroed.
  // y_mgrad_out: (out) y . Mgrad, zeroed.
  // d_grad_out: (out) d . grad, zeroed.
  // d_d_out: (out) |d|^2, zeroed.
  // grad_grad_out: (out) |grad|^2, zeroed.
  // Example: op.Initialize(&d_y, &y_my, &y_mgrad, &d_grad, &d_d, &grad_grad);
  void Initialize(
      GlobalScalar* d_y_out,
      GlobalScalar* y_my_out,
      GlobalScalar* y_mgrad_out,
      GlobalScalar* d_grad_out,
      GlobalScalar* d_d_out,
      GlobalScalar* grad_grad_out
  ) const {
    *d_y_out = GlobalScalar(0.0F);
    *y_my_out = GlobalScalar(0.0F);
    *y_mgrad_out = GlobalScalar(0.0F);
    *d_grad_out = GlobalScalar(0.0F);
    *d_d_out = GlobalScalar(0.0F);
    *grad_grad_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 5> kInputs = {
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradPrev, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgradPrev, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 6> kOutputs = {
      ArgData{FieldEnum::kSearchDotDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchDotGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchNormSq, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradNormSq, ArgIndex::kTarget},
  };
  // Adds the joint's six dot products into the sums.
  // Example: op(search, grad, grad_prev, m_grad, m_grad_prev, &d_y, ...);
  void operator()(
      const Acceleration& search,
      const Force& grad,
      const Force& grad_prev,
      const Acceleration& m_grad,
      const Acceleration& m_grad_prev,
      Scalar* d_y_out,
      Scalar* y_my_out,
      Scalar* y_mgrad_out,
      Scalar* d_grad_out,
      Scalar* d_d_out,
      Scalar* grad_grad_out
  ) const;
};
static_assert(engine::spec::OpLike<ConjugacyTermsOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ConjugacyTermsOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<ConjugacyTermsOp>);

// search = -Mgrad + beta search.
// Example: Ops<OpWalk<UpdateSearchOp, LinearBatched>>{{}}
struct UpdateSearchOp : SolverOp {
  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kBeta, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
  };
  // Writes the new search direction.
  // Example: op(m_grad, beta, &search);
  void operator()(
      const Acceleration& m_grad, const Scalar& beta, Acceleration* search_out
  ) const {
    *search_out = *search_out * beta.Value() - m_grad;
  }
};
static_assert(engine::spec::OpLike<UpdateSearchOp>);
static_assert(engine::spec::OpFitsViewLike<UpdateSearchOp, ContactSolverView>);

// Newton's direction, search = -H^-1 grad (the Mgrad the H^-1 passes just
// left), and grad . H^-1 grad for the convergence test.
// Example: Ops<OpWalk<NewtonSearchOp, LinearBatched>>{{}}
struct NewtonSearchOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kGradDotMgrad, ArgIndex::kTarget},
  };
  // Zeroes grad . P grad.
  //
  // g_mg_out: (out) the reduction's starting value.
  // Example: op.Initialize(&g_mg);
  void Initialize(GlobalScalar* g_mg_out) const {
    *g_mg_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradDotMgrad, ArgIndex::kTarget},
  };
  // Writes one joint's direction and its share of grad . H^-1 grad.
  // Example: op(grad, m_grad, &search, &g_mg);
  void operator()(
      const Force& grad,
      const Acceleration& m_grad,
      Acceleration* search_out,
      Scalar* g_mg_out
  ) const {
    *search_out = Acceleration::Zero() - m_grad;
    *g_mg_out += Scalar(grad.AsVector6().Dot(m_grad.AsVector6()));
  }
};
static_assert(engine::spec::OpLike<NewtonSearchOp>);
static_assert(engine::spec::OpFitsViewLike<NewtonSearchOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<NewtonSearchOp>);

// grad . M^-1 grad, CG's half of the convergence test.
// Example: Ops<OpWalk<ConvergenceTermsOp, LinearBatched>>{{}}
struct ConvergenceTermsOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInitInputs = {};
  static constexpr std::array<ArgData, 1> kInitOutputs = {
      ArgData{FieldEnum::kGradDotMgrad, ArgIndex::kTarget},
  };
  // Zeroes grad . P grad.
  //
  // g_mg_out: (out) the reduction's starting value.
  // Example: op.Initialize(&g_mg);
  void Initialize(GlobalScalar* g_mg_out) const {
    *g_mg_out = GlobalScalar(0.0F);
  }

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kMgrad, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kGradDotMgrad, ArgIndex::kTarget},
  };
  // Writes one joint's share of grad . M^-1 grad.
  // Example: op(grad, m_grad, &g_mg);
  void operator()(
      const Force& grad, const Acceleration& m_grad, Scalar* g_mg_out
  ) const {
    *g_mg_out += Scalar(grad.AsVector6().Dot(m_grad.AsVector6()));
  }
};
static_assert(engine::spec::OpLike<ConvergenceTermsOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ConvergenceTermsOp, ContactSolverView>);
static_assert(engine::spec::OpHasInit<ConvergenceTermsOp>);

// The constrained qacc, handed back to ABA's qdd for Euler to integrate.
// Example: Ops<OpWalk<FinishSolveOp, LinearBatched>>{{}}
struct FinishSolveOp : SolverOp {
  static constexpr std::array<ArgData, 1> kInputs = {
      ArgData{FieldEnum::kQacc, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kJointAcceleration, ArgIndex::kTarget},
  };
  // Copies qacc into qdd.
  // Example: op(qacc, &qdd);
  void operator()(const Acceleration& qacc, Acceleration* qdd_out) const {
    *qdd_out = qacc;
  }
};
static_assert(engine::spec::OpLike<FinishSolveOp>);
static_assert(engine::spec::OpFitsViewLike<FinishSolveOp, ContactSolverView>);

// ---------------------------------------------------------------------------
// Whole-sim scalar updates (GlobalTraversal)
// ---------------------------------------------------------------------------

// MuJoCo's warmstart(): start from whichever of qacc_smooth and the
// previous tick's qacc costs less -- alpha = 1 along search = qacc_warm -
// qacc_smooth takes the warmstart, alpha = 0 keeps qacc_smooth -- and make
// the first direction steepest descent.
// Example: Ops<OpWalk<ChooseWarmstartOp, Global>>{{}}
struct ChooseWarmstartOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kRowCostSmooth, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCostWarm, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMa, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kRestart, ArgIndex::kTarget},
  };
  // Picks alpha and sets the restart flag.
  // Example: op(cost_smooth, cost_warm, s_m_s, s_ma, &alpha, &restart);
  void operator()(
      const GlobalScalar& cost_smooth,
      const GlobalScalar& cost_warm,
      const GlobalScalar& s_m_s,
      const GlobalScalar& s_ma,
      GlobalScalar* alpha_out,
      GlobalScalar* restart_out
  ) const;
};
static_assert(engine::spec::OpLike<ChooseWarmstartOp>);
static_assert(engine::spec::
                  OpFitsViewLike<ChooseWarmstartOp, ContactSolverView>);

// Hager-Zhang's beta, exactly as mj_solPrimal's CG update computes it
// (MuJoCo's default; PRP only under mjCG_PRP), or 0 on a restart.
// Example: Ops<OpWalk<ConjugateOp, Global>>{{}}
struct ConjugateOp : SolverOp {
  static constexpr std::array<ArgData, 6> kInputs = {
      ArgData{FieldEnum::kSearchDotDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMDiff, ArgIndex::kTarget},
      ArgData{FieldEnum::kDiffDotMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchDotGrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchNormSq, ArgIndex::kTarget},
      ArgData{FieldEnum::kGradNormSq, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{FieldEnum::kBeta, ArgIndex::kTarget},
      ArgData{FieldEnum::kRestart, ArgIndex::kTarget},
  };
  // Writes beta, and clears the restart flag.
  // Example: op(d_y, y_my, y_mgrad, d_grad, d_d, grad_grad, &beta, &restart);
  void operator()(
      const GlobalScalar& d_y,
      const GlobalScalar& y_my,
      const GlobalScalar& y_mgrad,
      const GlobalScalar& d_grad,
      const GlobalScalar& d_d,
      const GlobalScalar& grad_grad,
      GlobalScalar* beta_out,
      GlobalScalar* restart_out
  ) const;
};
static_assert(engine::spec::OpLike<ConjugateOp>);
static_assert(engine::spec::OpFitsViewLike<ConjugateOp, ContactSolverView>);

// Whether to keep iterating: the expected improvement of the next step,
// 1/2 grad . P grad (P = H^-1 or M^-1, the cost's decrease along
// -P grad to second order), scaled by 1 / trace(M), against the tolerance
// -- MuJoCo's improvement test, predicted rather than measured. kContinue
// is 1 while it's above.
// Example: Ops<OpWalk<ConvergedOp, Global>>{ConvergedOp(tolerance)}
struct ConvergedOp : SolverOp {
  // An op stopping at `tolerance`.
  //
  // tolerance: the scaled expected improvement to stop below.
  // Example: ConvergedOp op(1e-6F);
  explicit ConvergedOp(float tolerance) : tolerance_(tolerance) {}

  static constexpr std::array<ArgData, 2> kInputs = {
      ArgData{FieldEnum::kGradDotMgrad, ArgIndex::kTarget},
      ArgData{FieldEnum::kImprovementScale, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{FieldEnum::kContinue, ArgIndex::kTarget},
  };
  // Compares the expected improvement with the tolerance.
  // Example: op(g_mg, scale, &keep_going);
  void operator()(
      const GlobalScalar& g_mg,
      const GlobalScalar& scale,
      GlobalScalar* continue_out
  ) const;

 private:
  float tolerance_;  // the scaled improvement to stop below
};
static_assert(engine::spec::OpLike<ConvergedOp>);
static_assert(engine::spec::OpFitsViewLike<ConvergedOp, ContactSolverView>);

// alpha = 0 with an unbounded bracket, before the line search's Newton
// steps.
// Example: Ops<OpWalk<BeginLineSearchOp, Global>>{{}}
struct BeginLineSearchOp : SolverOp {
  static constexpr std::array<ArgData, 0> kInputs = {};
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kStepLow, ArgIndex::kTarget},
      ArgData{FieldEnum::kStepHigh, ArgIndex::kTarget},
  };
  // Resets alpha and the bracket.
  // Example: op(&alpha, &low, &high);
  void operator()(
      GlobalScalar* alpha_out, GlobalScalar* low_out, GlobalScalar* high_out
  ) const;
};
static_assert(engine::spec::OpLike<BeginLineSearchOp>);
static_assert(engine::spec::
                  OpFitsViewLike<BeginLineSearchOp, ContactSolverView>);

// One safeguarded 1-D Newton step on the cost along the search direction:
// slope = rows' + alpha sMs + sMa, curvature = rows' + sMs. Alpha moves to
// the minimum of the local quadratic, unless that leaves the bracket the
// slopes seen so far establish (the cost is convex, so its slope only
// grows with alpha), in which case it bisects the bracket.
// Example: Ops<OpWalk<NewtonStepOp, Global>>{{}}
struct NewtonStepOp : SolverOp {
  static constexpr std::array<ArgData, 4> kInputs = {
      ArgData{FieldEnum::kRowSlope, ArgIndex::kTarget},
      ArgData{FieldEnum::kRowCurvature, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMSearch, ArgIndex::kTarget},
      ArgData{FieldEnum::kSearchMa, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{FieldEnum::kStep, ArgIndex::kTarget},
      ArgData{FieldEnum::kStepLow, ArgIndex::kTarget},
      ArgData{FieldEnum::kStepHigh, ArgIndex::kTarget},
  };
  // Takes one Newton step of alpha.
  // Example: op(row_slope, row_curvature, s_m_s, s_ma, &alpha, &low, &high);
  void operator()(
      const GlobalScalar& row_slope,
      const GlobalScalar& row_curvature,
      const GlobalScalar& s_m_s,
      const GlobalScalar& s_ma,
      GlobalScalar* alpha_out,
      GlobalScalar* low_out,
      GlobalScalar* high_out
  ) const;
};
static_assert(engine::spec::OpLike<NewtonStepOp>);
static_assert(engine::spec::OpFitsViewLike<NewtonStepOp, ContactSolverView>);

}  // namespace achilles::algorithms::contact_solver
