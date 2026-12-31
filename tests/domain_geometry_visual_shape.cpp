// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::VisualShape: the .arow's shape code read as a
// shape, a mesh's code, and a zero visual pose read as unrotated.
#include <gtest/gtest.h>

#include "domain/geometry/visual_shape.hpp"
#include "domain/spatial/transform.hpp"

using achilles::domain::geometry::MeshCode;
using achilles::domain::geometry::MeshIndexOf;
using achilles::domain::geometry::ShapeOf;
using achilles::domain::geometry::ToVisualPose;
using achilles::domain::geometry::VisualShape;
using Transform = achilles::domain::spatial::Transform<float>;

// Each code reads as its shape, rounding to the nearest; anything else, and
// the zero-fill, is a box.
TEST(VisualShapeOf, ReadsEachCodeAndDefaultsToABox) {
  EXPECT_EQ(ShapeOf(0.0F), VisualShape::kBox);
  EXPECT_EQ(ShapeOf(1.0F), VisualShape::kSphere);
  EXPECT_EQ(ShapeOf(2.0F), VisualShape::kCylinder);
  EXPECT_EQ(ShapeOf(-1.0F), VisualShape::kBox);
}

// Every code from kMesh up is a mesh, and gives back the index it was made
// from.
TEST(VisualShapeMeshCode, RoundTripsAMeshIndex) {
  EXPECT_EQ(ShapeOf(MeshCode(0)), VisualShape::kMesh);
  EXPECT_EQ(MeshIndexOf(MeshCode(0)), 0U);
  EXPECT_EQ(ShapeOf(MeshCode(255)), VisualShape::kMesh);
  EXPECT_EQ(MeshIndexOf(MeshCode(255)), 255U);
}

// A unit shape has no mesh index.
TEST(VisualShapeMeshCode, DiesForAUnitShape) {
  EXPECT_DEATH(MeshIndexOf(2.0F), "not a mesh");
}

// An all-zero rotation (an absent visual_pose) reads as identity; a real one
// is left alone.
TEST(VisualShapePose, AZeroRotationReadsAsIdentity) {
  const Transform zero(1.0F, 2.0F, 3.0F, 0.0F, 0.0F, 0.0F, 0.0F);
  const Transform pose = ToVisualPose(zero);
  EXPECT_FLOAT_EQ(pose.Rotation().W(), 1.0F);
  EXPECT_FLOAT_EQ(pose.Translation().Y(), 2.0F);
  const Transform turned(0.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F);
  EXPECT_FLOAT_EQ(ToVisualPose(turned).Rotation().X(), 1.0F);
  EXPECT_FLOAT_EQ(ToVisualPose(turned).Rotation().W(), 0.0F);
}
