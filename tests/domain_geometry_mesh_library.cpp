// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::geometry::TriangleMesh's checks and MeshLibrary: what it
// shares, and that a mesh stays put as more are added.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <string>

#include "domain/geometry/mesh_library.hpp"

using achilles::domain::geometry::MeshLibrary;
using achilles::domain::geometry::TriangleMesh;

namespace {

// One white triangle, its first vertex at x.
TriangleMesh Triangle(float x) {
  return {
      .vertices = {x, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1},
      .colors = {1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0},
      .indices = {0, 1, 2}
  };
}

}  // namespace

// Each way a mesh's arrays can disagree is caught before the GPU reads them.
TEST(TriangleMeshWhyInvalid, CatchesSizesAndIndicesThatDisagree) {
  EXPECT_FALSE(Triangle(0).WhyInvalid().has_value());
  EXPECT_TRUE(TriangleMesh{}.WhyInvalid().has_value());
  TriangleMesh partial = Triangle(0);
  partial.indices.push_back(0);
  EXPECT_TRUE(partial.WhyInvalid().has_value());
  TriangleMesh uncolored = Triangle(0);
  uncolored.colors.clear();
  EXPECT_TRUE(uncolored.WhyInvalid().has_value());
  TriangleMesh past_end = Triangle(0);
  past_end.indices[2] = 3;
  EXPECT_TRUE(past_end.WhyInvalid().has_value());
}

// The same mesh from the same source, as reloading a scene gives, is kept
// once; a changed file is a new mesh, leaving the old one to its users.
TEST(MeshLibraryAdd, SharesTheSameMeshAndKeepsChangedOnes) {
  MeshLibrary library;
  const std::uint32_t first = library.Add("a.obj", Triangle(0));
  const float* data = library.At(first).vertices.data();
  EXPECT_EQ(library.Add("a.obj", Triangle(0)), first);
  EXPECT_NE(library.Add("a.obj", Triangle(0.5F)), first);
  EXPECT_EQ(library.Size(), 2U);
  EXPECT_EQ(library.At(first).vertices.data(), data);
}

// An invalid mesh is a loader's bug.
TEST(MeshLibraryAdd, DiesGivenAnInvalidMesh) {
  MeshLibrary library;
  EXPECT_DEATH(library.Add("a.obj", TriangleMesh{}), "invalid mesh");
}

// Loaders check IsFull() first, so adding past it is a bug.
TEST(MeshLibraryAdd, DiesWhenFull) {
  MeshLibrary library;
  for (std::size_t i = 0; i < MeshLibrary::kCapacity; ++i) {
    EXPECT_FALSE(library.IsFull());
    library.Add(std::to_string(i), Triangle(0));
  }
  EXPECT_TRUE(library.IsFull());
  EXPECT_DEATH(library.Add("one more", Triangle(0)), "full");
}

// A mesh index past the end is a bad visual_shape code.
TEST(MeshLibraryAt, DiesPastTheEnd) {
  const MeshLibrary library;
  EXPECT_DEATH(library.At(0), "no such mesh");
}
