// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The sim quantities kinds and state handles can reach.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/transform.hpp"

// The physical quantities of the sim an attachment can ask for, by what they
// are rather than who computes them: a kind lists these in its SimInputs and
// receives each one's Value. One with a kName can also be sensed exactly, by a
// truth sensor attached under that name. Which field of the running sim holds
// one is the engine side's business
// (algorithms/attachment_kinds/attachment_bindings.hpp).
namespace achilles::domain::attachment::quantity {

// At the joint itself.
// q: the joint's pose relative to its parent's frame.
// Example: SimInputs<quantity::JointPosition>
struct JointPosition {
  using Value = spatial::Transform<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "joint_position";  // its truth sensor
};
// qd: the joint's generalized velocity.
// Example: SimInputs<quantity::JointVelocity>
struct JointVelocity {
  using Value = spatial::SpatialVelocity<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "joint_velocity";  // its truth sensor
};
// qdd: the joint's generalized acceleration.
// Example: SimInputs<quantity::JointAcceleration>
struct JointAcceleration {
  using Value = spatial::SpatialAcceleration<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "joint_acceleration";  // its truth sensor
};
// S: the joint's motion subspace.
// Example: SimInputs<quantity::JointSubspace>
struct JointSubspace {
  using Value = math::Matrix<float, 6, 6>;  // what a kind receives
};

// The body it moves, in world.
// The body's pose in world.
// Example: SimInputs<quantity::WorldTransform>
struct WorldTransform {
  using Value = spatial::Transform<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "world_transform";  // its truth sensor
};
// The body's spatial velocity, in its own frame.
// Example: SimInputs<quantity::SpatialVelocity>
struct SpatialVelocity {
  using Value = spatial::SpatialVelocity<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "spatial_velocity";  // its truth sensor
};
// The body's spatial acceleration, in its own frame.
// Example: SimInputs<quantity::SpatialAcceleration>
struct SpatialAcceleration {
  using Value = spatial::SpatialAcceleration<float>;  // what a kind receives
  static constexpr std::string_view kName =
      "spatial_acceleration";  // its truth sensor
};

// The body's collision shape.
// Where the body's collision shape sits, in its frame.
// Example: SimInputs<quantity::CollisionPose>
struct CollisionPose {
  using Value = spatial::Transform<float>;  // what a kind receives
};
// The collision shape's inner half-extents, m.
// Example: SimInputs<quantity::CollisionExtents>
struct CollisionExtents {
  using Value = math::Vector3<float>;  // what a kind receives
};
// How far the collision shape is swept out, m.
// Example: SimInputs<quantity::CollisionRadius>
struct CollisionRadius {
  using Value = math::Scalar<float>;  // what a kind receives
};
// How many collision groups there are, a bit each.
inline constexpr std::size_t kCollisionGroupBits = 16;
// The collision groups the body belongs to, its collision_group.
// Example: SimInputs<quantity::CollisionGroup>
struct CollisionGroup {
  // What a kind receives.
  using Value = math::ActivationMask<std::int32_t, kCollisionGroupBits>;
};

// How the body is seen (domain/geometry/visual_shape.hpp).
// Where the body is drawn, in its frame.
// Example: SimInputs<quantity::VisualPose>
struct VisualPose {
  using Value = spatial::Transform<float>;  // what a kind receives
};
// The drawn shape's half-extents, m.
// Example: SimInputs<quantity::VisualExtents>
struct VisualExtents {
  using Value = math::Vector3<float>;  // what a kind receives
};
// The drawn shape's rgb, each in [0, 1].
// Example: SimInputs<quantity::VisualColor>
struct VisualColor {
  using Value = math::Vector3<float>;  // what a kind receives
};
// The drawn shape's visual_shape code.
// Example: SimInputs<quantity::VisualShape>
struct VisualShape {
  using Value = math::Scalar<float>;  // what a kind receives
};

}  // namespace achilles::domain::attachment::quantity
