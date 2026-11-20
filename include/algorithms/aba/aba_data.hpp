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
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::aba {

enum class ABAField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,        // S
  kJointActivationMask,  // mask
  kFixedJointTransform,  // x_tree (joint's placement relative to parent body)
  kRigidBodyInertia,     // I
  kJointPosition,        // q
  kJointVelocity,        // qd
  kJointTorque,          // tau
  kJointTorqueNext,      // tau, next tick's (actuators write it)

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

template <ABAField F>
struct ABAFieldTraits;

// Every ABA field is indexed per joint and every joint's row placement
// must respect the shared JointTopology's parent/child dependencies (see
// aba_step.hpp's tree traversal and domain::JointTopology's own batch-
// safety assertion), so every field below binds
// Ordering = policy::ordering::TopologicalOrdering -- there is no ABA field
// that could safely use the (looser, no-cross-batch-dependency) default.
//
// kName is a field's one name: what a .arow field is matched
// against when loading (allocation::SimAllocator's Populate pass), and what a
// truth sensor of it is attached under (domain/sensing). The model
// inputs and the state ABA computes (world pose, body velocity, the
// accelerations) are named; ABA's internal scratch terms (articulated
// inertia, U, D^-1, bias terms, ...) aren't, and are left to Carve's
// zero-fill and each Op's own Initialize/Apply.
template <>
struct ABAFieldTraits<ABAField::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_subspace";
};
template <>
struct ABAFieldTraits<ABAField::kJointActivationMask> {
  using Assembler = ActivationMaskAssembler<6, ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_activation_mask";
};
template <>
struct ABAFieldTraits<ABAField::kFixedJointTransform> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "fixed_joint_transform";
};
template <>
struct ABAFieldTraits<ABAField::kRigidBodyInertia> {
  using Assembler = InertiaAssembler<ScalarOperationT>;
  using SharedAs = RigidBodyInertiaSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "rigid_body_inertia";
};
template <>
struct ABAFieldTraits<ABAField::kJointPosition> {
  // SharedAs = JointPositionSlot so Euler's IntegratePositionOp is
  // mutating this exact block, not a private, unconnected copy (see
  // shared_slots.hpp).
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
template <>
struct ABAFieldTraits<ABAField::kJointVelocity> {
  // SharedAs = JointVelocitySlot so Euler's IntegrateVelocityOp and
  // IntegratePositionOp both read/write this exact block.
  using Assembler = SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};
template <>
struct ABAFieldTraits<ABAField::kJointTorque> {
  // Double-buffered (policy/buffering/) so actuators
  // (algorithms/attachment) accumulate next tick's torque into one half
  // while this tick's ABA passes read the other; SwapTorqueStep
  // (aba_step.hpp) swaps them and zeroes the half handed back, so a tick's
  // torque is exactly what actuators applied for it. Each element is one
  // generalized joint coordinate (a column of kJointSubspace), not a
  // spatial axis. Not loaded from the .arow: a force that's always there is
  // a property of the mechanism (a passive actuator), not a command.
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using SharedAs = JointTorqueSlot;
  using Buffering = policy::buffering::
      DoubleBuffering<JointTorqueSlot, policy::buffering::BufferSide::kRead>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kJointTorqueNext> {
  // The same block as kJointTorque, seen from its write side: the half
  // actuators are accumulating into, which SwapTorqueStep zeroes.
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using SharedAs = JointTorqueSlot;
  using Buffering = policy::buffering::
      DoubleBuffering<JointTorqueSlot, policy::buffering::BufferSide::kWrite>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kParentToBodyTransform> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = ParentToBodyTransformSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kWorldTransform> {
  // SharedAs = WorldTransformSlot so a read-only consumer (e.g. the
  // attachments' sensors) can read this exact block rather than re-deriving
  // world pose from kJointPosition/kFixedJointTransform itself.
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = WorldTransformSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "world_transform";
};
template <>
struct ABAFieldTraits<ABAField::kSpatialVelocity> {
  using Assembler = SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = SpatialVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "spatial_velocity";
};
template <>
struct ABAFieldTraits<ABAField::kBiasAcceleration> {
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kArticulatedInertia> {
  using Assembler = InertiaOperatorAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kArticulatedBiasForce> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kUTerm> {
  using Assembler = InertiaOperatorAssembler<ScalarOperationT>;
  using SharedAs = UTermSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kDInvTerm> {
  using Assembler = InvertedInertiaOperatorAssembler<ScalarOperationT>;
  using SharedAs = DInvTermSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kJointBiasForce> {
  using Assembler = SpatialForceAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
template <>
struct ABAFieldTraits<ABAField::kJointAcceleration> {
  // SharedAs = JointAccelerationSlot so Euler's IntegrateVelocityOp reads
  // this exact block rather than a private, unconnected copy.
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};
template <>
struct ABAFieldTraits<ABAField::kSpatialAcceleration> {
  // SharedAs = SpatialAccelerationSlot so the contact solver can update it
  // to the constrained body acceleration as it solves.
  using Assembler = SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = SpatialAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "spatial_acceleration";
};
static_assert(engine::spec::FieldTraitsLike<ABAField, ABAFieldTraits>);

// ABAAlgorithm (which needs ABAStep) lives in aba_step.hpp -- ABAView and
// ABATopology don't depend on stepping at all, so they're computed directly
// here instead of via ABAAlgorithm::View, keeping this file usable (e.g. by
// aba_ops.hpp's own static_asserts) without pulling in aba_step.hpp.
using ABAView = engine::view::ViewFactory<ABAField, ABAFieldTraits>;
static_assert(engine::spec::ViewLike<ABAView, ABAField>);

using ABATopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<ABATopology>);

using ABAAlgorithm = engine::Algorithm<ABAField, ABAFieldTraits>;
static_assert(engine::AlgorithmLike<ABAAlgorithm>);

// What ABA seeds its base row with: the base's world pose and velocity, and
// its acceleration -- minus gravity for the common fixed-base case, or zero
// for a floating base with gravity applied as a force elsewhere.
struct ABAConfig {
  Transform world_base_transform = Transform::Identity();
  Velocity base_velocity = Velocity::Zero();
  Acceleration base_acceleration = Acceleration::Zero();
};

}  // namespace achilles::algorithms::aba