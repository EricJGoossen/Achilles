// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/shared_slots.hpp: every tag is its own type, so two
// quantities never alias one block by mistake. Compile-time only.
#include <type_traits>

#include "algorithms/shared_slots.hpp"
#include "util/tmp.hpp"

namespace algorithms = achilles::algorithms;

namespace {

using Tags = achilles::util::TypeList<
    algorithms::JointSubspaceSlot,
    algorithms::JointPositionSlot,
    algorithms::JointVelocitySlot,
    algorithms::JointAccelerationSlot,
    algorithms::JointTorqueSlot,
    algorithms::WorldTransformSlot,
    algorithms::CollisionExtentsSlot,
    algorithms::CollisionRadiusSlot,
    algorithms::CollisionPoseSlot,
    algorithms::CollisionMarginSlot,
    algorithms::WorldShapePoseSlot,
    algorithms::BoundsOverlapSlot,
    algorithms::RigidBodyInertiaSlot,
    algorithms::ParentToBodyTransformSlot,
    algorithms::SpatialVelocitySlot,
    algorithms::UTermSlot,
    algorithms::DInvTermSlot,
    algorithms::SpatialAccelerationSlot,
    algorithms::ContactNormalSlot,
    algorithms::ContactDistanceSlot,
    algorithms::ContactPointSlot,
    algorithms::ContactActiveSlot,
    algorithms::JointLimitMarginSlot,
    algorithms::JointLimitDistanceSlot,
    algorithms::JointLimitSideSlot,
    algorithms::JointLimitActiveSlot,
    algorithms::AttachmentOutputSlot,
    algorithms::SimClockSlot>;

}  // namespace

static_assert(std::is_same_v<achilles::util::UniqueT<Tags>, Tags>);
