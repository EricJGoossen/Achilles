// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The contact solver: its fields, their traits and its view.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "algorithms/row_sets/collision_pairs.hpp"
#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/inertia.hpp"
#include "domain/spatial/transform.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "engine/algorithm.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/indexing/global_indexing.hpp"
#include "policy/indexing/group_indexing.hpp"
#include "policy/indexing/row_indexing.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/blocked_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::contact_solver {

// One value per (edge, slot) row of a pair: row e is edge e, column k is slot
// k, the narrow phase's kContactDistance slot.
using ContactRows =
    math::Matrix<MathematicalT, kPyramidEdges, kSweptBoxContactSlots>;
// A pair's pyramid edge directions in the world: column e is edge e.
using EdgeDirections = math::Matrix<MathematicalT, 3, kPyramidEdges>;
// MuJoCo's solref: (timeconst, dampratio).
using Solref = math::Matrix<MathematicalT, 2, 1>;
// MuJoCo's solimp: (d0, dwidth, width, midpoint, power).
using Solimp = math::Matrix<MathematicalT, 5, 1>;
// MuJoCo's body_invweight0: (translational, rotational).
using InvWeight = math::Matrix<MathematicalT, 2, 1>;

// The contact solver's fields: ABA's, the narrow phase's and the limit
// detector's shared outputs, its loaded parameters, its once-per-sim weights,
// and its CG state and scratch.
enum class ContactSolverField : uint8_t {
  // --- ABA's factors and state (shared, read-only here) ---
  kJointSubspace,          // S
  kJointActivationMask,    // which of the joint's DOFs exist
  kRigidBodyInertia,       // I
  kParentToBodyTransform,  // x_up
  kWorldTransform,         // x_world
  kSpatialVelocity,        // v (body frame)
  kUTerm,                  // U
  kDInvTerm,               // D^-1
  kJointVelocity,          // qd
  kJointAcceleration,      // qdd: qacc_smooth in, constrained qacc out
  kSpatialAcceleration,    // a: ABA's (smooth) in, constrained out

  // --- Narrow-phase contacts (shared, read-only here) ---
  kCollisionMargin,  // m
  kContactNormal,    // n (world, source -> target)
  kContactDistance,  // per slot
  kContactPoint,     // per slot (world)
  kContactActive,    // per (slot, lane)

  // --- Joint-limit rows (shared, read-only here) ---
  kJointLimitMargin,  // m
  kLimitDistance,     // per DOF
  kLimitSide,         // per DOF, +1 lower / -1 upper
  kLimitActive,       // per DOF bits

  // --- Per-body contact parameters (loaded) ---
  kContactFriction,  // sliding mu, unitless
  kContactSolref,    // (timeconst, dampratio)
  kContactSolimp,    // (d0, dwidth, width, midpoint, power)

  // --- Per-joint limit parameters (loaded) ---
  kJointLimitSolref,  // (timeconst, dampratio)
  kJointLimitSolimp,  // (d0, dwidth, width, midpoint, power)

  // --- Set up once per sim (mj_setConst) ---
  kInverseInertia,    // Omega: body acceleration per unit body wrench (body)
  kInvWeight,         // body_invweight0 (translational, rotational)
  kDofInvWeight,      // dof_invweight0, per DOF
  kCompositeInertia,  // I_c: the body's and its subtree's inertia (body)

  // --- Joint-space CG state ---
  kQaccSmooth,       // qacc_smooth
  kQacc,             // qacc (persists across ticks: the warmstart)
  kMa,               // M (qacc - qacc_smooth)
  kSearch,           // search direction
  kMSearch,          // M search
  kConstraintForce,  // J^T f
  kGrad,             // M (qacc - qacc_smooth) - J^T f
  kGradPrev,         // last iteration's kGrad
  kMgrad,            // M^-1 grad
  kMgradPrev,        // last iteration's kMgrad

  // --- Per-body pass scratch ---
  kBodyAcceleration,   // body motion of a joint-space vector (body)
  kBodyForce,          // subtree force accumulator (body)
  kBodyWrenchTarget,   // contact wrench, as a pair's target (world)
  kBodyWrenchSource,   // contact wrench, as a pair's source (world)
  kInverseBiasForce,   // M^-1's articulated bias p (body)
  kInverseJointForce,  // M^-1's u

  // --- Newton's Hessian factors ---
  kBodyStiffnessTarget,  // K_b of the rows a body is a pair's target in (world)
  kBodyStiffnessSource,  // K_b of the rows a body is a pair's source in (world)
  kHessianInertia,       // I_H: I + K_b, plus what the subtree passes up (body)
  kHessianU,             // U_H = I_H S
  kHessianDInv,          // D_H^-1, D_H = S^T U_H + active limit rows' D

  // --- Per-pair contact rows ---
  kEdgeDirections,  // pyramid edges (world)
  kRowPoint,        // contact points, zeroed where inactive (world)
  kRowReference,    // aref
  kRowWeight,       // D = 1/R, zero where inactive
  kRowResidual,     // J qacc - aref
  kRowSearch,       // J search

  // --- Per-joint limit rows, one per DOF ---
  kLimitWeight,    // D = 1/R, zero where inactive
  kLimitResidual,  // J qacc - aref
  kLimitSearch,    // J search

  // --- Whole-sim scalars ---
  kStep,              // line-search alpha
  kStepLow,           // alpha bracket, cost decreasing below it
  kStepHigh,          // alpha bracket, cost increasing above it
  kRowSlope,          // rows' d cost / d alpha at alpha
  kRowCurvature,      // rows' d^2 cost / d alpha^2 at alpha
  kRowCostSmooth,     // rows' cost at qacc_smooth
  kRowCostWarm,       // rows' cost at the warmstart
  kSearchMSearch,     // search . M search
  kSearchMa,          // search . Ma
  kSearchDotDiff,     // d . y, d = search, y = grad - grad_prev (Hager-Zhang)
  kDiffDotMDiff,      // y . My, My = Mgrad - Mgrad_prev
  kDiffDotMgrad,      // y . Mgrad
  kSearchDotGrad,     // d . grad
  kSearchNormSq,      // |d|^2
  kGradNormSq,        // |grad|^2
  kBeta,              // CG beta
  kRestart,           // 1 while the next direction must be steepest descent
  kInertiaTrace,      // trace(M), at the initial pose
  kImprovementScale,  // 1 / trace(M) (MuJoCo's scale)
  kGradDotMgrad,      // grad . P grad, twice the expected improvement
  kContinue,          // 1 while the solve hasn't converged

  kCount
};
static_assert(engine::spec::FieldEnumLike<ContactSolverField>);

// How each ContactSolverField is stored (the specializations below).
// Example: ContactSolverFieldTraits<ContactSolverField::kQacc>::Ordering
template <ContactSolverField F>
struct ContactSolverFieldTraits;

// One value per joint, on ABA's TopologicalOrdering, numbered once for every
// Algorithm.
// Example: struct Traits<kQacc> : RowField<AccelerationAssembler> {};
template <typename A>
struct RowField {
  using Assembler = A;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// One value per pair, on CollisionPairs, lined up with the narrow phase's.
// Example: struct Traits<kRowWeight> : PairField<RowsAssembler> {};
template <typename A>
struct PairField {
  using Assembler = A;
  using Ordering = row_sets::CollisionPairs;
  using Layout = policy::layout::PlanarLayout;
};
// One value for the whole sim (GlobalIndexing).
// Example: struct Traits<kStep> : GlobalField<ScalarAssembler> {};
template <typename A>
struct GlobalField : RowField<A> {
  using Indexing = policy::indexing::GlobalIndexing;
};

// A RowField shared through Slot.
// Example: struct Traits<kJointVelocity> : SharedRowField<A, Slot> {};
template <typename A, typename Slot>
struct SharedRowField : RowField<A> {
  using SharedAs = Slot;
};
// A row field of large batched values (6x6 matrices, inertia operators),
// stored a lane group at a time so passes read them in place.
// Example: struct Traits<kInverseInertia> : BlockedRowField<Assembler> {};
template <typename A>
struct BlockedRowField : RowField<A> {
  using Layout = policy::layout::BlockedLayout;
};
// A BlockedRowField shared through Slot.
// Example: struct Traits<kUTerm> : SharedBlockedRowField<A, UTermSlot> {};
template <typename A, typename Slot>
struct SharedBlockedRowField : BlockedRowField<A> {
  using SharedAs = Slot;
};
// A PairField shared through Slot.
// Example: struct Traits<kContactNormal> : SharedPairField<A, Slot> {};
template <typename A, typename Slot>
struct SharedPairField : PairField<A> {
  using SharedAs = Slot;
};

// The solver's scalar, force, acceleration and row assemblers.
using ScalarAssembler = algorithms::ScalarAssembler<ScalarOperationT>;
using ForceAssembler = SpatialForceAssembler<ScalarOperationT>;
using AccelerationAssembler = SpatialAccelerationAssembler<ScalarOperationT>;
using RowsAssembler =
    MatrixAssembler<ScalarOperationT, kPyramidEdges, kSweptBoxContactSlots>;

// --- ABA (shared) ---
// S: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kJointSubspace>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointSubspace>
    : SharedBlockedRowField<
          Matrix6x6Assembler<ScalarOperationT>,
          JointSubspaceSlot> {
  static constexpr std::string_view kName = "joint_subspace";
};
// Which of the joint's DOFs exist: ABA's, read-only.
// Example: auto m = view.Field<ContactSolverField::kJointActivationMask>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointActivationMask>
    : SharedRowField<
          ActivationMaskAssembler<6, ScalarOperationT>,
          JointActivationMaskSlot> {
  static constexpr std::string_view kName = "joint_activation_mask";
};
// I: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kRigidBodyInertia>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRigidBodyInertia>
    : SharedRowField<InertiaAssembler<ScalarOperationT>, RigidBodyInertiaSlot> {
  static constexpr std::string_view kName = "rigid_body_inertia";
};
// x_up: ABA's, read-only.
// Example: auto x = view.Field<ContactSolverField::kParentToBodyTransform>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kParentToBodyTransform>
    : SharedRowField<
          TransformAssembler<ScalarOperationT>,
          ParentToBodyTransformSlot> {};
// x_world: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kWorldTransform>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kWorldTransform>
    : SharedRowField<TransformAssembler<ScalarOperationT>, WorldTransformSlot> {
};
// v: ABA's body-frame velocity, read-only.
// Example: auto field = view.Field<ContactSolverField::kSpatialVelocity>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSpatialVelocity>
    : SharedRowField<
          SpatialVelocityAssembler<ScalarOperationT>,
          SpatialVelocitySlot> {};
// U: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kUTerm>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kUTerm>
    : SharedBlockedRowField<
          InertiaOperatorAssembler<ScalarOperationT>,
          UTermSlot> {};
// D^-1: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kDInvTerm>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kDInvTerm>
    : SharedBlockedRowField<
          InvertedInertiaOperatorAssembler<ScalarOperationT>,
          DInvTermSlot> {};
// qd: ABA's, read-only.
// Example: auto field = view.Field<ContactSolverField::kJointVelocity>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointVelocity>
    : SharedRowField<
          SpatialVelocityAssembler<ScalarOperationT>,
          JointVelocitySlot> {
  static constexpr std::string_view kName = "joint_velocity";
};
// qdd: ABA's qacc_smooth in, the constrained qacc out.
// Example: auto field = view.Field<ContactSolverField::kJointAcceleration>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointAcceleration>
    : SharedRowField<AccelerationAssembler, JointAccelerationSlot> {};
// a: ABA's smooth body acceleration in, the constrained one out.
// Example: auto field = view.Field<ContactSolverField::kSpatialAcceleration>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSpatialAcceleration>
    : SharedRowField<AccelerationAssembler, SpatialAccelerationSlot> {};

// --- Narrow phase (shared) ---
// m: the broad phase's shape margin, read-only.
// Example: auto field = view.Field<ContactSolverField::kCollisionMargin>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kCollisionMargin>
    : SharedRowField<ScalarAssembler, CollisionMarginSlot> {
  static constexpr std::string_view kName = "collision_margin";
};
// n: the narrow phase's world normal, source toward target.
// Example: auto field = view.Field<ContactSolverField::kContactNormal>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactNormal>
    : SharedPairField<Vector3Assembler<ScalarOperationT>, ContactNormalSlot> {};
// The narrow phase's signed distance per slot.
// Example: auto field = view.Field<ContactSolverField::kContactDistance>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactDistance>
    : SharedPairField<
          MatrixAssembler<ScalarOperationT, kSweptBoxContactSlots, 1>,
          ContactDistanceSlot> {};
// The narrow phase's world point per slot.
// Example: auto field = view.Field<ContactSolverField::kContactPoint>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactPoint>
    : SharedPairField<
          MatrixAssembler<ScalarOperationT, 3, kSweptBoxContactSlots>,
          ContactPointSlot> {};
// The narrow phase's active bits, per (slot, lane).
// Example: auto field = view.Field<ContactSolverField::kContactActive>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactActive>
    : RowField<ActivationMaskAssembler<kLanes * kSweptBoxContactSlots>> {
  using SharedAs = ContactActiveSlot;
  using Ordering = row_sets::CollisionPairs;
  using Indexing = policy::indexing::GroupIndexing<kLanes>;
};

// --- Joint limits (shared) ---
// m: the joint's limit margin, read-only.
// Example: auto field = view.Field<ContactSolverField::kJointLimitMargin>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointLimitMargin>
    : SharedRowField<ScalarAssembler, JointLimitMarginSlot> {
  static constexpr std::string_view kName = "joint_limit_margin";
};
// The detector's distance per DOF to the nearer end.
// Example: auto field = view.Field<ContactSolverField::kLimitDistance>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitDistance>
    : SharedRowField<JointCoordinatesAssembler, JointLimitDistanceSlot> {};
// The detector's nearer end per DOF: +1 lower, -1 upper.
// Example: auto field = view.Field<ContactSolverField::kLimitSide>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitSide>
    : SharedRowField<JointCoordinatesAssembler, JointLimitSideSlot> {};
// The detector's active bit per DOF.
// Example: auto field = view.Field<ContactSolverField::kLimitActive>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitActive>
    : SharedRowField<JointMaskAssembler, JointLimitActiveSlot> {};

// --- Per-body contact parameters ---
// MuJoCo's geom sliding friction mu, loaded. A body giving none reads the
// zero-fill, taken as MuJoCo's defaults: friction 1, solref (0.02, 1), solimp
// (0.9, 0.95, 0.001, 0.5, 2).
// Example: auto field = view.Field<ContactSolverField::kContactFriction>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactFriction>
    : RowField<ScalarAssembler> {
  static constexpr std::string_view kName = "contact_friction";
};
// The body's contact solref (timeconst, dampratio), loaded.
// Example: auto field = view.Field<ContactSolverField::kContactSolref>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactSolref>
    : RowField<MatrixAssembler<ScalarOperationT, 2, 1>> {
  static constexpr std::string_view kName = "contact_solref";
};
// The body's contact solimp (d0, dwidth, width, midpoint, power), loaded.
// Example: auto field = view.Field<ContactSolverField::kContactSolimp>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContactSolimp>
    : RowField<MatrixAssembler<ScalarOperationT, 5, 1>> {
  static constexpr std::string_view kName = "contact_solimp";
};

// --- Per-joint limit parameters ---
// MuJoCo's jnt_solref (timeconst, dampratio), loaded; zero reads as the
// contact defaults.
// Example: auto field = view.Field<ContactSolverField::kJointLimitSolref>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointLimitSolref>
    : RowField<MatrixAssembler<ScalarOperationT, 2, 1>> {
  static constexpr std::string_view kName = "joint_limit_solref";
};
// MuJoCo's jnt_solimp (d0, dwidth, width, midpoint, power), loaded; zero
// reads as the contact defaults.
// Example: auto field = view.Field<ContactSolverField::kJointLimitSolimp>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kJointLimitSolimp>
    : RowField<MatrixAssembler<ScalarOperationT, 5, 1>> {
  static constexpr std::string_view kName = "joint_limit_solimp";
};

// --- Set up once ---
// Omega: body acceleration per unit body wrench, in the body frame; set
// once per sim.
// Example: auto field = view.Field<ContactSolverField::kInverseInertia>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kInverseInertia>
    : BlockedRowField<Matrix6x6Assembler<ScalarOperationT>> {};
// MuJoCo's body_invweight0 (translational, rotational); set once per sim.
// Example: auto field = view.Field<ContactSolverField::kInvWeight>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kInvWeight>
    : RowField<MatrixAssembler<ScalarOperationT, 2, 1>> {};
// MuJoCo's dof_invweight0, per DOF; set once per sim.
// Example: auto field = view.Field<ContactSolverField::kDofInvWeight>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kDofInvWeight>
    : RowField<JointCoordinatesAssembler> {};
// I_c: the body's and its subtree's inertia, in the body frame; set once per
// sim.
// Example: auto field = view.Field<ContactSolverField::kCompositeInertia>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kCompositeInertia>
    : BlockedRowField<InertiaOperatorAssembler<ScalarOperationT>> {};

// --- Newton's Hessian factors ---
// K_b of the contact rows a body is a pair's target in, in world.
// Example: auto field = view.Field<ContactSolverField::kBodyStiffnessTarget>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyStiffnessTarget>
    : BlockedRowField<InertiaOperatorAssembler<ScalarOperationT>> {};
// K_b of the contact rows a body is a pair's source in, in world.
// Example: auto field = view.Field<ContactSolverField::kBodyStiffnessSource>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyStiffnessSource>
    : BlockedRowField<InertiaOperatorAssembler<ScalarOperationT>> {};
// I_H: I + K_b, plus what the subtree passes up, in the body frame.
// Example: auto field = view.Field<ContactSolverField::kHessianInertia>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kHessianInertia>
    : BlockedRowField<InertiaOperatorAssembler<ScalarOperationT>> {};
// U_H = I_H S.
// Example: auto field = view.Field<ContactSolverField::kHessianU>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kHessianU>
    : BlockedRowField<InertiaOperatorAssembler<ScalarOperationT>> {};
// D_H^-1, D_H = S^T U_H plus the active limit rows' D.
// Example: auto field = view.Field<ContactSolverField::kHessianDInv>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kHessianDInv>
    : BlockedRowField<InvertedInertiaOperatorAssembler<ScalarOperationT>> {};

// --- Joint-space CG state ---
// qacc_smooth: ABA's unconstrained qdd.
// Example: auto field = view.Field<ContactSolverField::kQaccSmooth>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kQaccSmooth>
    : RowField<AccelerationAssembler> {};
// qacc: persists across ticks as the warmstart.
// Example: auto field = view.Field<ContactSolverField::kQacc>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kQacc>
    : RowField<AccelerationAssembler> {};
// M (qacc - qacc_smooth).
// Example: auto field = view.Field<ContactSolverField::kMa>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kMa>
    : RowField<ForceAssembler> {};
// The CG search direction.
// Example: auto field = view.Field<ContactSolverField::kSearch>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearch>
    : RowField<AccelerationAssembler> {};
// M search.
// Example: auto field = view.Field<ContactSolverField::kMSearch>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kMSearch>
    : RowField<ForceAssembler> {};
// J^T f.
// Example: auto field = view.Field<ContactSolverField::kConstraintForce>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kConstraintForce>
    : RowField<ForceAssembler> {};
// The gradient: M (qacc - qacc_smooth) - J^T f.
// Example: auto field = view.Field<ContactSolverField::kGrad>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kGrad>
    : RowField<ForceAssembler> {};
// Last iteration's gradient.
// Example: auto field = view.Field<ContactSolverField::kGradPrev>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kGradPrev>
    : RowField<ForceAssembler> {};
// M^-1 grad.
// Example: auto field = view.Field<ContactSolverField::kMgrad>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kMgrad>
    : RowField<AccelerationAssembler> {};
// Last iteration's M^-1 grad.
// Example: auto field = view.Field<ContactSolverField::kMgradPrev>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kMgradPrev>
    : RowField<AccelerationAssembler> {};

// --- Per-body pass scratch ---
// Scratch: the body motion of a joint-space vector, in the body frame.
// Example: auto field = view.Field<ContactSolverField::kBodyAcceleration>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyAcceleration>
    : RowField<AccelerationAssembler> {};
// Scratch: a subtree's force accumulator, in the body frame.
// Example: auto field = view.Field<ContactSolverField::kBodyForce>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyForce>
    : RowField<ForceAssembler> {};
// Scratch: a contact's world wrench on the pair's target.
// Example: auto field = view.Field<ContactSolverField::kBodyWrenchTarget>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyWrenchTarget>
    : RowField<ForceAssembler> {};
// Scratch: a contact's world wrench on the pair's source.
// Example: auto field = view.Field<ContactSolverField::kBodyWrenchSource>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBodyWrenchSource>
    : RowField<ForceAssembler> {};
// Scratch: M^-1's articulated bias p, in the body frame.
// Example: auto field = view.Field<ContactSolverField::kInverseBiasForce>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kInverseBiasForce>
    : RowField<ForceAssembler> {};
// Scratch: M^-1's u.
// Example: auto field = view.Field<ContactSolverField::kInverseJointForce>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kInverseJointForce>
    : RowField<ForceAssembler> {};

// --- Per-pair contact rows ---
// A pair's world pyramid edges.
// Example: auto field = view.Field<ContactSolverField::kEdgeDirections>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kEdgeDirections>
    : PairField<MatrixAssembler<ScalarOperationT, 3, kPyramidEdges>> {};
// A pair's world contact points, zeroed where inactive.
// Example: auto field = view.Field<ContactSolverField::kRowPoint>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowPoint>
    : PairField<MatrixAssembler<ScalarOperationT, 3, kSweptBoxContactSlots>> {};
// Each contact row's aref.
// Example: auto field = view.Field<ContactSolverField::kRowReference>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowReference>
    : PairField<RowsAssembler> {};
// Each contact row's D = 1/R, zero where inactive.
// Example: auto field = view.Field<ContactSolverField::kRowWeight>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowWeight>
    : PairField<RowsAssembler> {};
// Each contact row's J qacc - aref.
// Example: auto field = view.Field<ContactSolverField::kRowResidual>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowResidual>
    : PairField<RowsAssembler> {};
// Each contact row's J search.
// Example: auto field = view.Field<ContactSolverField::kRowSearch>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowSearch>
    : PairField<RowsAssembler> {};

// --- Per-joint limit rows ---
// Each limit row's D = 1/R, zero where inactive.
// Example: auto field = view.Field<ContactSolverField::kLimitWeight>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitWeight>
    : RowField<JointCoordinatesAssembler> {};
// Each limit row's J qacc - aref.
// Example: auto field = view.Field<ContactSolverField::kLimitResidual>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitResidual>
    : RowField<JointCoordinatesAssembler> {};
// Each limit row's J search.
// Example: auto field = view.Field<ContactSolverField::kLimitSearch>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kLimitSearch>
    : RowField<JointCoordinatesAssembler> {};

// --- Whole-sim scalars ---
// The line search's alpha.
// Example: auto field = view.Field<ContactSolverField::kStep>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kStep>
    : GlobalField<ScalarAssembler> {};
// The alpha bracket's low end: cost decreasing below it.
// Example: auto field = view.Field<ContactSolverField::kStepLow>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kStepLow>
    : GlobalField<ScalarAssembler> {};
// The alpha bracket's high end: cost increasing above it.
// Example: auto field = view.Field<ContactSolverField::kStepHigh>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kStepHigh>
    : GlobalField<ScalarAssembler> {};
// The rows' d cost / d alpha at alpha.
// Example: auto field = view.Field<ContactSolverField::kRowSlope>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowSlope>
    : GlobalField<ScalarAssembler> {};
// The rows' d^2 cost / d alpha^2 at alpha.
// Example: auto field = view.Field<ContactSolverField::kRowCurvature>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowCurvature>
    : GlobalField<ScalarAssembler> {};
// The rows' cost at qacc_smooth.
// Example: auto field = view.Field<ContactSolverField::kRowCostSmooth>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowCostSmooth>
    : GlobalField<ScalarAssembler> {};
// The rows' cost at the warmstart.
// Example: auto field = view.Field<ContactSolverField::kRowCostWarm>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRowCostWarm>
    : GlobalField<ScalarAssembler> {};
// search . M search.
// Example: auto field = view.Field<ContactSolverField::kSearchMSearch>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearchMSearch>
    : GlobalField<ScalarAssembler> {};
// search . Ma.
// Example: auto field = view.Field<ContactSolverField::kSearchMa>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearchMa>
    : GlobalField<ScalarAssembler> {};
// d . y, a Hager-Zhang term: d = search, y = grad - grad_prev.
// Example: auto field = view.Field<ContactSolverField::kSearchDotDiff>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearchDotDiff>
    : GlobalField<ScalarAssembler> {};
// y . My, a Hager-Zhang term: My = Mgrad - Mgrad_prev.
// Example: auto field = view.Field<ContactSolverField::kDiffDotMDiff>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kDiffDotMDiff>
    : GlobalField<ScalarAssembler> {};
// y . Mgrad, a Hager-Zhang term.
// Example: auto field = view.Field<ContactSolverField::kDiffDotMgrad>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kDiffDotMgrad>
    : GlobalField<ScalarAssembler> {};
// d . grad.
// Example: auto field = view.Field<ContactSolverField::kSearchDotGrad>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearchDotGrad>
    : GlobalField<ScalarAssembler> {};
// |d|^2.
// Example: auto field = view.Field<ContactSolverField::kSearchNormSq>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kSearchNormSq>
    : GlobalField<ScalarAssembler> {};
// |grad|^2.
// Example: auto field = view.Field<ContactSolverField::kGradNormSq>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kGradNormSq>
    : GlobalField<ScalarAssembler> {};
// CG's beta.
// Example: auto field = view.Field<ContactSolverField::kBeta>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kBeta>
    : GlobalField<ScalarAssembler> {};
// 1 while the next direction must be steepest descent.
// Example: auto field = view.Field<ContactSolverField::kRestart>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kRestart>
    : GlobalField<ScalarAssembler> {};
// trace(M) at the initial pose; set once per sim.
// Example: auto field = view.Field<ContactSolverField::kInertiaTrace>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kInertiaTrace>
    : GlobalField<ScalarAssembler> {};
// 1 / trace(M), MuJoCo's scale for its tolerance; set once per sim.
// Example: auto field = view.Field<ContactSolverField::kImprovementScale>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kImprovementScale>
    : GlobalField<ScalarAssembler> {};
// grad . P grad, P = H^-1 or M^-1: twice the expected improvement.
// Example: auto field = view.Field<ContactSolverField::kGradDotMgrad>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kGradDotMgrad>
    : GlobalField<ScalarAssembler> {};
// 1 while the solve hasn't converged: what the iterations repeat on.
// Example: auto field = view.Field<ContactSolverField::kContinue>();
template <>
struct ContactSolverFieldTraits<ContactSolverField::kContinue>
    : GlobalField<ScalarAssembler> {};
static_assert(engine::spec::FieldTraitsLike<
              ContactSolverField,
              ContactSolverFieldTraits>);

// The contact solver's View.
using ContactSolverView =
    engine::view::ViewFactory<ContactSolverField, ContactSolverFieldTraits>;
static_assert(engine::spec::ViewLike<ContactSolverView, ContactSolverField>);

// The tree the solver's body passes walk.
using ContactSolverTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<ContactSolverTopology>);

// The contact solver, as hosted (registry.hpp).
using ContactSolverAlgorithm =
    engine::Algorithm<ContactSolverField, ContactSolverFieldTraits>;
static_assert(engine::AlgorithmLike<ContactSolverAlgorithm>);

// Which of MuJoCo's primal constraint solvers runs (opt.solver). Both minimize
// the same cost, so a converged answer doesn't depend on the choice; they
// differ in how fast they get there.
enum class ContactSolver : std::uint8_t {
  kNewton,  // H^-1 grad steps, H = M + J^T D J (MuJoCo's default)
  kCG,      // M^-1-preconditioned conjugate gradient

  kCount
};

// Which solver runs, and when it stops early. MuJoCo's own tolerance, 1e-8, is
// for doubles: in floats rounding keeps the improvement from getting that
// small, so the solve would run to its iteration cap.
// Example: config.contact_solver.solver = ContactSolver::kNewton;
struct ContactSolverSettings {
  ContactSolver solver = ContactSolver::kCG;  // which solver
  // The solve stops once an iteration's expected improvement, scaled by
  // 1 / trace(M) as MuJoCo scales it, is below this (opt.tolerance).
  float tolerance = 1e-6F;
};

// What the contact solver reads from the sim's config. interface::SimConfig
// derives from it.
// Example: UpdateStep::Step(sim_state, ContactSolverConfig{}, dt);
struct ContactSolverConfig {
  ContactSolverSettings contact_solver;  // the solver and its tolerance
};

}  // namespace achilles::algorithms::contact_solver
