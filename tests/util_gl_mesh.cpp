// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::gl::SolidMesh: a mesh's buffers on the GPU, its instances,
// and its ownership across moves. Needs the GPU.
#include <gtest/gtest.h>

#include <utility>
#include <vector>

#include "domain/geometry/unit_meshes.hpp"
#include "util/gl/gpu.hpp"
#include "util/gl/mesh.hpp"

using achilles::util::gl::SolidMesh;
using achilles::util::gl::WhyUnavailable;

// Uploads, takes instances, draws, and survives being moved and move-
// assigned with its buffers released once: no GL error, no double free.
TEST(SolidMesh, UploadsDrawsAndMoves) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  const auto cube = achilles::domain::geometry::UnitCube();
  SolidMesh mesh(cube.vertices, cube.indices, {});
  std::vector<float> instances(2 * SolidMesh::kInstanceFloats, 0.0F);
  mesh.SetInstances(instances);
  mesh.Draw();
  SolidMesh moved(std::move(mesh));
  moved.Draw();
  SolidMesh assigned(cube.vertices, cube.indices, cube.vertices);
  assigned = std::move(moved);
  assigned.SetInstances({});
  assigned.Draw();  // no instances: draws nothing
}

// Colors for only some vertices would have the GPU read past them.
TEST(SolidMesh, DiesGivenColorsForSomeVertices) {
  const auto cube = achilles::domain::geometry::UnitCube();
  EXPECT_DEATH(
      SolidMesh(cube.vertices, cube.indices, cube.vertices.subspan(6)),
      "every vertex"
  );
}
