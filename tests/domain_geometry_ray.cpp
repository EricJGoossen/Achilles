// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::Ray: a range sensor's beam, and the point it
// reaches at a distance.
#include <gtest/gtest.h>

#include "domain/geometry/ray.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::geometry::Ray;
using achilles::domain::geometry::RayHit;
using Vector3 = achilles::domain::math::Vector3<float>;

// At(t) is the origin moved t along the direction: where a lidar return at
// range t lies.
TEST(Ray, AtMovesAlongTheDirection) {
  const Ray<float> ray(Vector3(1.0F, 2.0F, 3.0F), Vector3(0.0F, 0.0F, 1.0F));
  const Vector3 p = ray.At(2.5F);
  EXPECT_FLOAT_EQ(p.X(), 1.0F);
  EXPECT_FLOAT_EQ(p.Y(), 2.0F);
  EXPECT_FLOAT_EQ(p.Z(), 5.5F);
  EXPECT_FLOAT_EQ(ray.Origin().X(), 1.0F);
  EXPECT_FLOAT_EQ(ray.Direction().Z(), 1.0F);
}

// A hit carries its distance and whether anything was hit.
TEST(Ray, AHitCarriesItsDistance) {
  const RayHit<float> hit{4.0F, true};
  EXPECT_FLOAT_EQ(hit.distance, 4.0F);
  EXPECT_TRUE(hit.hit);
}
