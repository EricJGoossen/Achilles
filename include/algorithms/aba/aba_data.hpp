// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ABA, articulated-body dynamics: its fields, their traits and its view.

#pragma once

#include <cstddef>
#include <string_view>

#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/inertia.hpp"
#include "domain/spatial/transform.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "engine/algorithm.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/blocked_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::aba {

// The articulated-body algorithm's fields: its model inputs, the per-body
// state it propagates, its joint-space scratch and its outputs.
enum class ABAField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,        // S
  kJointActivationMask,  // mask
  kFixedJointTransform,  // x_tree: the joint's placement in its parent body
  kRigidBodyInertia,     // I
  kJointPosition,        // q
  kJointVelocity,        // qd
  kJointTorque,          // tau, N m or N per joint coordinate
  kJointTorqueNext,      // tau's write half: actuators accumulate into it

  // --- Per-body state, propagated outward then inward  ---
  kParentToBodyTransform,  // x_up (Op1 out; Op2/Op3 in)
  kWorldTransform,         // x_world (out) / x_world_parent (in)
  kSpatialVelocity,        // v (out) / v_parent (in)
  kBiasAcceleration,       // c (Op1 out; Op2/Op3 in)
  kArticulatedInertia,     // I_A (Op1 out, Op2 in) / I_A_parent (Op2 out)
  kArticulatedBiasForce,   // p (Op1 out, Op2 in) / p_parent (Op2 out)

  // --- Joint-space scratch, produced in Op2, consumed in Op3 only ---
  kUTerm,           // U (U = I_A S)
  kDInvTerm,        // D_inv (D = S^T U)
  kJointBiasForce,  // u (u = tau - S^T p)

  // --- Final outputs (Op3) ---
  kJointAcceleration,    // qdd
  kSpatialAcceleration,  // a (out) / a_parent (in, next body)

  kCount
};
static_assert(engine::spec::FieldEnumLike<ABAField>);

// How each ABAField is stored (the specializations below). Every field is on
// TopologicalOrdering, since the tree passes need parents before children. A
// kName is what a .arow field is matched against and what a truth sensor of it
// is attached under; model inputs and computed state are named, scratch isn't.
// Example: ABAFieldTraits<ABAField::kJointTorque>::Buffering
template <ABAField F>
struct ABAFieldTraits;

// S: each DOF's motion axis, loaded; shared with every integrator.
// Example: auto S = view.Field<ABAField::kJointSubspace>();
template <>
struct ABAFieldTraits<ABAField::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
  static constexpr std::string_view kName = "joint_subspace";
};
// Which of the six DOFs the joint has, loaded.
// Example: auto mask = view.Field<ABAField::kJointActivationMask>();
template <>
struct ABAFieldTraits<ABAField::kJointActivationMask> {
  using Assembler = ActivationMaskAssembler<6, ScalarOperationT>;
  using SharedAs = JointActivationMaskSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_activation_mask";
};
// x_tree: the joint's placement in its parent body, loaded.
// Example: auto x_tree = view.Field<ABAField::kFixedJointTransform>();
template <>
struct ABAFieldTraits<ABAField::kFixedJointTransform> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "fixed_joint_transform";
};
// I: the body's rigid inertia, loaded; shared with the contact solver.
// Example: auto I = view.Field<ABAField::kRigidBodyInertia>();
template <>
struct ABAFieldTraits<ABAField::kRigidBodyInertia> {
  using Assembler = InertiaAssembler<ScalarOperationT>;
  using SharedAs = RigidBodyInertiaSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "rigid_body_inertia";
};
// q, loaded: shared with every integrator, which moves it in place
// (shared_slots.hpp).
// Example: auto q = view.Field<ABAField::kJointPosition>();
template <>
struct ABAFieldTraits<ABAField::kJointPosition> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
// qd, loaded: shared with every integrator, which moves it in place.
// Example: auto qd = view.Field<ABAField::kJointVelocity>();
template <>
struct ABAFieldTraits<ABAField::kJointVelocity> {
  using Assembler = SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};
// tau, the read half: double-buffered so actuators accumulate next tick's
// torque into the other half while ABA reads this one; SwapTorqueStep swaps
// them. One element per joint coordinate. Not loaded: a constant force belongs
// to a passive actuator, not the mechanism.
// Example: auto tau = view.Field<ABAField::kJointTorque>();
template <>
struct ABAFieldTraits<ABAField::kJointTorque> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using SharedAs = JointTorqueSlot;
  using Buffering = policy::buffering::
      DoubleBuffering<JointTorqueSlot, policy::buffering::BufferSide::kRead>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// kJointTorque's write half: what actuators accumulate into, zeroed by
// SwapTorqueStep.
// Example: auto tau_next = view.Field<ABAField::kJointTorqueNext>();
template <>
struct ABAFieldTraits<ABAField::kJointTorqueNext> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using SharedAs = JointTorqueSlot;
  using Buffering = policy::buffering::
      DoubleBuffering<JointTorqueSlot, policy::buffering::BufferSide::kWrite>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// x_up, private scratch; shared with the contact solver.
// Example: auto x_up = view.Field<ABAField::kParentToBodyTransform>();
template <>
struct ABAFieldTraits<ABAField::kParentToBodyTransform> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = ParentToBodyTransformSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// x_world: shared, so sensors and the collision pipeline read the pose
// ABA computed rather than re-derive it.
// Example: auto x_world = view.Field<ABAField::kWorldTransform>();
template <>
struct ABAFieldTraits<ABAField::kWorldTransform> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = WorldTransformSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "world_transform";
};
// v: the body's spatial velocity, shared with readers.
// Example: auto v = view.Field<ABAField::kSpatialVelocity>();
template <>
struct ABAFieldTraits<ABAField::kSpatialVelocity> {
  using Assembler = SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = SpatialVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "spatial_velocity";
};
// c, private scratch.
// Example: auto c = view.Field<ABAField::kBiasAcceleration>();
template <>
struct ABAFieldTraits<ABAField::kBiasAcceleration> {
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// I_A, private scratch.
// Example: auto I_A = view.Field<ABAField::kArticulatedInertia>();
template <>
struct ABAFieldTraits<ABAField::kArticulatedInertia> {
  using Assembler = InertiaOperatorAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
};
// p, private scratch.
// Example: auto p = view.Field<ABAField::kArticulatedBiasForce>();
template <>
struct ABAFieldTraits<ABAField::kArticulatedBiasForce> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// U, scratch shared with the contact solver.
// Example: auto U = view.Field<ABAField::kUTerm>();
template <>
struct ABAFieldTraits<ABAField::kUTerm> {
  using Assembler = InertiaOperatorAssembler<ScalarOperationT>;
  using SharedAs = UTermSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
};
// D^-1, scratch shared with the contact solver.
// Example: auto D_inv = view.Field<ABAField::kDInvTerm>();
template <>
struct ABAFieldTraits<ABAField::kDInvTerm> {
  using Assembler = InvertedInertiaOperatorAssembler<ScalarOperationT>;
  using SharedAs = DInvTermSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
};
// u, private scratch.
// Example: auto u = view.Field<ABAField::kJointBiasForce>();
template <>
struct ABAFieldTraits<ABAField::kJointBiasForce> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// qdd: shared, so every integrator reads the qdd ABA solved.
// Example: auto qdd = view.Field<ABAField::kJointAcceleration>();
template <>
struct ABAFieldTraits<ABAField::kJointAcceleration> {
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};
// a: shared, so the contact solver can update it to the constrained
// acceleration as it solves.
// Example: auto a = view.Field<ABAField::kSpatialAcceleration>();
template <>
struct ABAFieldTraits<ABAField::kSpatialAcceleration> {
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = SpatialAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "spatial_acceleration";
};
static_assert(engine::spec::FieldTraitsLike<ABAField, ABAFieldTraits>);

// ABA's View.
using ABAView = engine::view::ViewFactory<ABAField, ABAFieldTraits>;
static_assert(engine::spec::ViewLike<ABAView, ABAField>);

// The tree ABA's passes walk.
using ABATopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<ABATopology>);

// ABA, as hosted (registry.hpp).
using ABAAlgorithm = engine::Algorithm<ABAField, ABAFieldTraits>;
static_assert(engine::AlgorithmLike<ABAAlgorithm>);

// What ABA seeds its base row with: the base's world pose, velocity and
// acceleration (minus gravity for a fixed base, or zero for a floating base
// with gravity applied as a force). interface::SimConfig derives from it.
// Example: ABAStep::Step(sim_state, ABAConfig{}, dt);
struct ABAConfig {
  Transform world_base_transform = Transform::Identity();  // base in world
  Velocity base_velocity = Velocity::Zero();               // rad/s and m/s
  Acceleration base_acceleration = Acceleration::Zero();   // m/s^2, -gravity
};

}  // namespace achilles::algorithms::aba