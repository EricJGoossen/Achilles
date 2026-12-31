// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The tags that make fields of different algorithms one block.
// Doc: docs/code/algorithms_shared_slots.md

#pragma once

namespace achilles::algorithms {

// Shared-slot tags (engine::FieldHasSlot): a field naming one as its SharedAs
// shares one block with every other field naming it, so Euler's kJointVelocity
// is ABA's. Declared here since no one Algorithm owns them. Every field naming
// a tag must agree on its shape, which SimAllocator asserts.
//
// S, ABA's, read by every integrator and the joint-limit detector.
// Example: using SharedAs = JointSubspaceSlot;
struct JointSubspaceSlot;
// Which of a joint's six DOFs exist, ABA's, loaded once.
// Example: using SharedAs = JointActivationMaskSlot;
struct JointActivationMaskSlot;
// q, ABA's, moved by every integrator.
// Example: using SharedAs = JointPositionSlot;
struct JointPositionSlot;
// qd, ABA's, moved by every integrator.
// Example: using SharedAs = JointVelocitySlot;
struct JointVelocitySlot;
// qdd, ABA's, read by every integrator.
// Example: using SharedAs = JointAccelerationSlot;
struct JointAccelerationSlot;
// ABA's double-buffered tau: both halves are one block, and this is the
// buffer group whose parity SwapTorqueStep flips.
// Example: using SharedAs = JointTorqueSlot;
struct JointTorqueSlot;
// x_world, ABA's, read by sensors and the broad phase rather than re-derived.
// Example: using SharedAs = WorldTransformSlot;
struct WorldTransformSlot;
// The broad phase's shape half-extents, read by the narrow phase.
// Example: using SharedAs = CollisionExtentsSlot;
struct CollisionExtentsSlot;
// The broad phase's shape radius, read by the narrow phase.
// Example: using SharedAs = CollisionRadiusSlot;
struct CollisionRadiusSlot;
// The broad phase's collision groups, read by a lidar told to ignore some.
// Example: using SharedAs = CollisionGroupSlot;
struct CollisionGroupSlot;
// The shape's frame in its body, read by the narrow phase and the lidar.
// Example: using SharedAs = CollisionPoseSlot;
struct CollisionPoseSlot;
// The broad phase's shape margin, read by the narrow phase.
// Example: using SharedAs = CollisionMarginSlot;
struct CollisionMarginSlot;
// The shape's world pose, composed by the broad phase for the narrow phase.
// Example: using SharedAs = WorldShapePoseSlot;
struct WorldShapePoseSlot;
// The broad phase's candidate bits, read by the narrow phase.
// Example: using SharedAs = BoundsOverlapSlot;
struct BoundsOverlapSlot;
// I, ABA's, read by the contact solver to apply M and M^-1.
// Example: using SharedAs = RigidBodyInertiaSlot;
struct RigidBodyInertiaSlot;
// x_up, ABA's, read by the contact solver.
// Example: using SharedAs = ParentToBodyTransformSlot;
struct ParentToBodyTransformSlot;
// v, ABA's, read by the contact solver and sensors.
// Example: using SharedAs = SpatialVelocitySlot;
struct SpatialVelocitySlot;
// U, ABA's, read by the contact solver.
// Example: using SharedAs = UTermSlot;
struct UTermSlot;
// D^-1, ABA's, read by the contact solver.
// Example: using SharedAs = DInvTermSlot;
struct DInvTermSlot;
// a, ABA's, carried along by the contact solver so it ends constrained.
// Example: using SharedAs = SpatialAccelerationSlot;
struct SpatialAccelerationSlot;
// The narrow phase's contact normals, read by the contact solver.
// Example: using SharedAs = ContactNormalSlot;
struct ContactNormalSlot;
// The narrow phase's contact distances, read by the contact solver.
// Example: using SharedAs = ContactDistanceSlot;
struct ContactDistanceSlot;
// The narrow phase's contact points, read by the contact solver.
// Example: using SharedAs = ContactPointSlot;
struct ContactPointSlot;
// The narrow phase's active bits, read by the contact solver.
// Example: using SharedAs = ContactActiveSlot;
struct ContactActiveSlot;
// The joint margin, read by the detector and the contact solver.
// Example: using SharedAs = JointLimitMarginSlot;
struct JointLimitMarginSlot;
// The detector's limit distances, read by the contact solver.
// Example: using SharedAs = JointLimitDistanceSlot;
struct JointLimitDistanceSlot;
// The detector's limit sides, read by the contact solver.
// Example: using SharedAs = JointLimitSideSlot;
struct JointLimitSideSlot;
// The detector's active bits, read by the contact solver.
// Example: using SharedAs = JointLimitActiveSlot;
struct JointLimitActiveSlot;

// The attachments' output buffer: kOutput and kPublished are one block, and
// this is the buffer group whose parity ReadStep flips.
// Example: using SharedAs = AttachmentOutputSlot;
struct AttachmentOutputSlot;
// The sim's one clock, advanced by TickStep and read by the attachments.
// Example: using SharedAs = SimClockSlot;
struct SimClockSlot;

}  // namespace achilles::algorithms
