// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The shape a body is drawn as.

#pragma once

#include <cassert>
#include <cmath>
#include <cstdint>

#include "domain/math/quaternion.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::domain::geometry {

// The shape a body is seen as (its .arow `visual_shape`): drawn at its
// `visual_pose` in the body's frame, sized by its `visual_extents`
// half-extents, colored by its `visual_color`. A body whose extents are zero
// is never seen; one with no `visual_shape` is a box, and one with no
// `visual_pose` sits on its joint's frame.
enum class VisualShape : std::uint8_t {
  kBox = 0,       // the default
  kSphere = 1,    // radius extents.x
  kCylinder = 2,  // along its own y, radius x, half-length y
  kMesh = 3,      // a MeshLibrary mesh, scaled by its extents
};

// The code of a MeshLibrary mesh: kMesh's own, plus the mesh's index.
//
// index: the mesh's index in the library.
// Returns: the `visual_shape` code.
// Example: values = {MeshCode(index)};
inline float MeshCode(std::uint32_t index) {
  return static_cast<float>(VisualShape::kMesh) + static_cast<float>(index);
}

// The shape a `visual_shape` code names, rounding to the nearest: every code
// from kMesh up is a mesh, and anything unrecognized is a box.
//
// code: the .arow code, as the field stores it.
// Returns: the shape.
// Example: VisualShape shape = ShapeOf(reading.shape);
inline VisualShape ShapeOf(float code) {
  if (code > 0.5F && code < 1.5F) {
    return VisualShape::kSphere;
  }
  if (code > 1.5F && code < 2.5F) {
    return VisualShape::kCylinder;
  }
  if (code > 2.5F) {
    return VisualShape::kMesh;
  }
  return VisualShape::kBox;
}

// Which MeshLibrary mesh a code names.
//
// code: the .arow code, as the field stores it.
// Returns: the mesh's index in the library.
// Requires: ShapeOf(code) is kMesh.
// Example: std::uint32_t index = MeshIndexOf(reading.shape);
inline std::uint32_t MeshIndexOf(float code) {
  assert(
      ShapeOf(code) == VisualShape::kMesh && "MeshIndexOf: not a mesh's code."
  );
  return static_cast<std::uint32_t>(std::lround(code)) -
         static_cast<std::uint32_t>(VisualShape::kMesh);
}

// A `visual_pose` as a transform: an unset (all-zero) rotation reads as
// identity, the same convention a collision pose follows.
//
// T: a scalar float type.
// pose: the field's value.
// Returns: the pose, with a valid rotation.
// Example: auto body_from_visual = ToVisualPose(reading.pose);
template <typename T>
spatial::Transform<T> ToVisualPose(const spatial::Transform<T>& pose) {
  const math::Quaternion<T>& q = pose.Rotation();
  const bool is_zero =
      q.W() == T{0} && q.X() == T{0} && q.Y() == T{0} && q.Z() == T{0};
  return {
      pose.Translation(),
      math::Quaternion<T>(is_zero ? T{1} : q.W(), q.X(), q.Y(), q.Z())
  };
}

}  // namespace achilles::domain::geometry
