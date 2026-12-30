// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry's unit meshes: every index names a vertex, every
// normal is unit length, and each mesh fills the unit shape it stands for --
// what a camera scales into each body's look.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "domain/geometry/unit_meshes.hpp"

using achilles::domain::geometry::UnitCube;
using achilles::domain::geometry::UnitCylinder;
using achilles::domain::geometry::UnitCylinderStripe;
using achilles::domain::geometry::UnitMesh;
using achilles::domain::geometry::UnitSphere;

namespace {

constexpr std::size_t kFloatsPerVertex = 6;  // position, then normal

// Whole triangles, every index in range, every normal of unit length.
void ExpectWellFormed(const UnitMesh& mesh) {
  ASSERT_EQ(mesh.vertices.size() % kFloatsPerVertex, 0U);
  ASSERT_EQ(mesh.indices.size() % 3, 0U);
  const std::size_t vertices = mesh.vertices.size() / kFloatsPerVertex;
  for (const std::uint32_t index : mesh.indices) {
    EXPECT_LT(index, vertices);
  }
  for (std::size_t v = 0; v < vertices; ++v) {
    const float* n = &mesh.vertices[(v * kFloatsPerVertex) + 3];
    EXPECT_NEAR(
        std::sqrt((n[0] * n[0]) + (n[1] * n[1]) + (n[2] * n[2])), 1.0F, 1e-4F
    );
  }
}

// The largest |coordinate| along `axis` over every vertex.
float Reach(const UnitMesh& mesh, std::size_t axis) {
  float reach = 0.0F;
  for (std::size_t i = axis; i < mesh.vertices.size(); i += kFloatsPerVertex) {
    reach = std::max(reach, std::abs(mesh.vertices[i]));
  }
  return reach;
}

}  // namespace

// Twelve triangles reaching exactly +-1 on every axis.
TEST(UnitMeshes, TheCubeIsTheUnitCube) {
  const UnitMesh cube = UnitCube();
  ExpectWellFormed(cube);
  EXPECT_EQ(cube.indices.size(), 36U);
  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_FLOAT_EQ(Reach(cube, axis), 1.0F);
  }
}

// Every vertex on the unit sphere, its normal its own position.
TEST(UnitMeshes, TheSphereIsTheUnitSphere) {
  const UnitMesh sphere = UnitSphere();
  ExpectWellFormed(sphere);
  for (std::size_t i = 0; i < sphere.vertices.size(); i += kFloatsPerVertex) {
    const float* p = &sphere.vertices[i];
    EXPECT_NEAR(
        std::sqrt((p[0] * p[0]) + (p[1] * p[1]) + (p[2] * p[2])), 1.0F, 1e-4F
    );
    EXPECT_NEAR(p[3], p[0], 1e-4F);
  }
}

// Radius 1 about y, y in [-1, 1]; the stripe sits just outside it.
TEST(UnitMeshes, TheCylinderAndItsStripeAreAboutY) {
  const UnitMesh cylinder = UnitCylinder();
  ExpectWellFormed(cylinder);
  EXPECT_NEAR(Reach(cylinder, 0), 1.0F, 1e-5F);
  EXPECT_NEAR(Reach(cylinder, 1), 1.0F, 1e-5F);
  const UnitMesh stripe = UnitCylinderStripe();
  ExpectWellFormed(stripe);
  EXPECT_GT(Reach(stripe, 0), 1.0F);
  EXPECT_LT(Reach(stripe, 0), 1.1F);
}
