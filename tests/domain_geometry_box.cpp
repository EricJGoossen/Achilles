// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::Box: an oriented box's projection, support point,
// vertices, half-width along an axis and the face facing a direction -- the
// narrow phase's every query.
#include <gtest/gtest.h>

#include <cmath>

#include "domain/geometry/box.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::geometry::Box;
using Vector3 = achilles::domain::math::Vector3<float>;
using Matrix3x3 = achilles::domain::math::Matrix<float, 3, 3>;
using Quaternion = achilles::domain::math::Quaternion<float>;

namespace {

// Half-extents (1, 2, 3), centered at (10, 0, 0), unrotated.
Box<float> Axial() {
  return {
      Vector3(10.0F, 0.0F, 0.0F),
      Matrix3x3::Identity(),
      Vector3(1.0F, 2.0F, 3.0F)
  };
}

// A unit cube turned a quarter turn about z: its x axis is the world's y.
Box<float> Turned() {
  const float h = std::sqrt(0.5F);
  return {
      Vector3(0.0F, 0.0F, 0.0F),
      Quaternion(h, 0.0F, 0.0F, h).ToRotationMatrix(),
      Vector3(1.0F, 0.5F, 0.25F)
  };
}

}  // namespace

// A point outside clamps to the box's surface; one inside stays put: the
// closest point a sphere's center has on a box.
TEST(BoxProject, ClampsAPointOntoTheBox) {
  const Vector3 outside = Axial().Project(Vector3(20.0F, 5.0F, -1.0F));
  EXPECT_FLOAT_EQ(outside.X(), 11.0F);
  EXPECT_FLOAT_EQ(outside.Y(), 2.0F);
  EXPECT_FLOAT_EQ(outside.Z(), -1.0F);
  const Vector3 inside = Axial().Project(Vector3(10.5F, 0.0F, 0.0F));
  EXPECT_FLOAT_EQ(inside.X(), 10.5F);
}

// The support point is the corner farthest along a direction, in the box's
// own rotation.
TEST(BoxSupport, IsTheCornerFarthestAlongTheDirection) {
  const Vector3 s = Turned().Support(Vector3(0.0F, 1.0F, 1.0F));
  EXPECT_NEAR(s.Y(), 1.0F, 1e-6F);  // its x half-extent, along world y
  EXPECT_NEAR(s.Z(), 0.25F, 1e-6F);
}

// The eight vertices are every sign of every half-extent.
TEST(BoxVertex, VisitsEveryCorner) {
  const Box<float> box = Axial();
  EXPECT_FLOAT_EQ(box.Vertex(0).X(), 9.0F);
  EXPECT_FLOAT_EQ(box.Vertex(0).Y(), -2.0F);
  EXPECT_FLOAT_EQ(box.Vertex(7).X(), 11.0F);
  EXPECT_FLOAT_EQ(box.Vertex(7).Z(), 3.0F);
}

// The half-width along an axis is sum |a_i . L| h_i: a separating-axis
// test's projection, turned with the box.
TEST(BoxHalfWidth, IsTheProjectedHalfExtents) {
  EXPECT_NEAR(Turned().HalfWidth(Vector3(0.0F, 1.0F, 0.0F)), 1.0F, 1e-6F);
  EXPECT_NEAR(Turned().HalfWidth(Vector3(1.0F, 0.0F, 0.0F)), 0.5F, 1e-6F);
}

// The face along a direction is the one most facing it, outward.
TEST(BoxFaceAlong, PicksTheFaceMostFacingTheDirection) {
  const auto face = Axial().FaceAlong(Vector3(0.0F, 0.0F, -1.0F));
  EXPECT_FLOAT_EQ(face.Center().Z(), -3.0F);
  EXPECT_FLOAT_EQ(face.Normal().Z(), -1.0F);
}
