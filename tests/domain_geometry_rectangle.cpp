// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::Rectangle: a box's face, its corners and edges,
// and clipping a segment to it -- the face manifold's building blocks.
#include <gtest/gtest.h>

#include "domain/geometry/rectangle.hpp"
#include "domain/geometry/segment.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::geometry::Rectangle;
using achilles::domain::geometry::Segment;
using Vector3 = achilles::domain::math::Vector3<float>;

namespace {

// The z = 1 face of a box, 2 by 1 across, facing +z.
Rectangle<float> Face() {
  return {
      Vector3(0.0F, 0.0F, 1.0F),
      Vector3(0.0F, 0.0F, 1.0F),
      Vector3(1.0F, 0.0F, 0.0F),
      Vector3(0.0F, 1.0F, 0.0F),
      1.0F,
      0.5F
  };
}

}  // namespace

// The corners go round the face, so consecutive ones share an edge.
TEST(Rectangle, CornersGoRoundTheFace) {
  const Rectangle<float> face = Face();
  EXPECT_FLOAT_EQ(face.Corner(0).X(), 1.0F);
  EXPECT_FLOAT_EQ(face.Corner(0).Y(), 0.5F);
  EXPECT_FLOAT_EQ(face.Corner(2).X(), -1.0F);
  EXPECT_FLOAT_EQ(face.Corner(2).Y(), -0.5F);
  const Segment<float> edge = face.Edge(3);
  EXPECT_FLOAT_EQ(edge.End().X(), face.Corner(0).X());
  EXPECT_FLOAT_EQ(edge.End().Y(), face.Corner(0).Y());
}

// Height is signed along the normal; Hit is where a ray meets the plane.
TEST(Rectangle, MeasuresHeightAndHitsThePlane) {
  const Rectangle<float> face = Face();
  EXPECT_FLOAT_EQ(face.Height(Vector3(0.3F, 0.2F, 1.5F)), 0.5F);
  EXPECT_FLOAT_EQ(face.Height(Vector3(0.0F, 0.0F, 0.0F)), -1.0F);
  const Vector3 hit =
      face.Hit(Vector3(0.5F, 0.0F, 3.0F), Vector3(0.0F, 0.0F, -1.0F));
  EXPECT_FLOAT_EQ(hit.X(), 0.5F);
  EXPECT_FLOAT_EQ(hit.Z(), 1.0F);
}

// A segment crossing the face is cut to the part over it: an incident edge
// clipped to the reference face's side planes.
TEST(RectangleClip, CutsASegmentToThePartOverTheFace) {
  const auto clipped = Face().Clip(
      Segment<float>(Vector3(-3.0F, 0.0F, 1.2F), Vector3(3.0F, 0.0F, 1.2F))
  );
  EXPECT_TRUE(clipped.valid);
  EXPECT_NEAR(clipped.segment.Start().X(), -1.0F, 1e-5F);
  EXPECT_NEAR(clipped.segment.End().X(), 1.0F, 1e-5F);
  EXPECT_NEAR(clipped.segment.Start().Z(), 1.2F, 1e-6F);
}

// A segment wholly beside the face has nothing over it.
TEST(RectangleClip, ASegmentBesideTheFaceIsInvalid) {
  const auto clipped = Face().Clip(
      Segment<float>(Vector3(-3.0F, 2.0F, 1.0F), Vector3(3.0F, 2.0F, 1.0F))
  );
  EXPECT_FALSE(clipped.valid);
}

// Select picks a whole rectangle per lane: the face manifold picks the
// reference face this way, never by branching.
TEST(Rectangle, SelectPicksAWholeRectangle) {
  const Rectangle<float> other(
      Vector3(5.0F, 0.0F, 0.0F),
      Vector3(1.0F, 0.0F, 0.0F),
      Vector3(0.0F, 1.0F, 0.0F),
      Vector3(0.0F, 0.0F, 1.0F),
      1.0F,
      1.0F
  );
  EXPECT_FLOAT_EQ(
      Rectangle<float>::Select(true, Face(), other).Center().Z(), 1.0F
  );
  EXPECT_FLOAT_EQ(
      Rectangle<float>::Select(false, Face(), other).Center().X(), 5.0F
  );
}
