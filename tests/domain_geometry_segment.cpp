// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::Segment: a line segment, and the closest points
// between two of them -- the narrow phase's edge-edge contact.
#include <gtest/gtest.h>

#include "domain/geometry/segment.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::geometry::Segment;
using Vector3 = achilles::domain::math::Vector3<float>;

// At(t) runs from Start at 0 to End at 1.
TEST(Segment, AtRunsFromStartToEnd) {
  const Segment<float> s(Vector3(0.0F, 0.0F, 0.0F), Vector3(2.0F, 0.0F, 0.0F));
  EXPECT_FLOAT_EQ(s.At(0.5F).X(), 1.0F);
  EXPECT_FLOAT_EQ(s.Direction().X(), 2.0F);
}

// Two crossing segments a unit apart: the closest points are where they
// cross, on each.
TEST(SegmentClosestPoints, CrossingSegmentsMeetAtTheirCrossing) {
  const Segment<float> a(Vector3(-1.0F, 0.0F, 0.0F), Vector3(1.0F, 0.0F, 0.0F));
  const Segment<float> b(Vector3(0.0F, -1.0F, 1.0F), Vector3(0.0F, 1.0F, 1.0F));
  const auto [on_a, on_b] = a.ClosestPoints(b);
  EXPECT_NEAR(on_a.X(), 0.0F, 1e-6F);
  EXPECT_NEAR(on_a.Y(), 0.0F, 1e-6F);
  EXPECT_NEAR(on_b.Y(), 0.0F, 1e-6F);
  EXPECT_NEAR(on_b.Z(), 1.0F, 1e-6F);
}

// Past either end the points clamp to the ends: the closest pair of two
// segments, not of their lines.
TEST(SegmentClosestPoints, ClampsToTheEnds) {
  const Segment<float> a(Vector3(0.0F, 0.0F, 0.0F), Vector3(1.0F, 0.0F, 0.0F));
  const Segment<float> b(Vector3(3.0F, -1.0F, 0.0F), Vector3(3.0F, 1.0F, 0.0F));
  const auto [on_a, on_b] = a.ClosestPoints(b);
  EXPECT_NEAR(on_a.X(), 1.0F, 1e-6F);
  EXPECT_NEAR(on_b.X(), 3.0F, 1e-6F);
  EXPECT_NEAR(on_b.Y(), 0.0F, 1e-6F);
}

// Parallel segments have no unique pair; any pair found must still lie on
// both and be the right distance apart, never a division by zero.
TEST(SegmentClosestPoints, ParallelSegmentsGiveAPairTheRightDistanceApart) {
  const Segment<float> a(Vector3(0.0F, 0.0F, 0.0F), Vector3(2.0F, 0.0F, 0.0F));
  const Segment<float> b(Vector3(1.0F, 1.0F, 0.0F), Vector3(3.0F, 1.0F, 0.0F));
  const auto [on_a, on_b] = a.ClosestPoints(b);
  EXPECT_NEAR((on_b - on_a).Norm(), 1.0F, 1e-5F);
}

// A degenerate (zero-length) segment acts as a point.
TEST(SegmentClosestPoints, AZeroLengthSegmentIsAPoint) {
  const Segment<float> point(
      Vector3(0.5F, 2.0F, 0.0F), Vector3(0.5F, 2.0F, 0.0F)
  );
  const Segment<float> a(Vector3(0.0F, 0.0F, 0.0F), Vector3(1.0F, 0.0F, 0.0F));
  const auto [on_point, on_a] = point.ClosestPoints(a);
  EXPECT_NEAR(on_point.Y(), 2.0F, 1e-6F);
  EXPECT_NEAR(on_a.X(), 0.5F, 1e-5F);
  EXPECT_NEAR(on_a.Y(), 0.0F, 1e-6F);
}
