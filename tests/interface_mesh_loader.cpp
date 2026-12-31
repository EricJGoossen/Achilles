// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers interface::LoadMesh: an .obj's faces, normals and materials, and
// each way a file can be wrong.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include "domain/geometry/mesh_library.hpp"
#include "interface/mesh_loader.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::geometry::TriangleMesh;
using achilles::interface::LoadMesh;
using achilles::interface::MeshLoadError;
using achilles::test_support::TempDir;

namespace {

// Loads an .obj holding `text`.
TriangleMesh Load(const std::string& text) {
  TempDir dir;
  return LoadMesh(dir.Write("mesh.obj", text));
}

constexpr const char* kSquare = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

}  // namespace

// A square splits into two triangles sharing two vertices, facing the way
// its corners wind, and white without a material.
TEST(LoadMesh, SplitsAFaceAndGivesItAFlatNormal) {
  const TriangleMesh mesh = Load(std::string(kSquare) + "f 1 2 3 4\n");
  EXPECT_EQ(mesh.indices.size(), 6U);
  ASSERT_EQ(mesh.vertices.size(), 4U * 6U);
  EXPECT_FLOAT_EQ(mesh.vertices[5], 1.0F);
  const std::vector<float> white = {1, 1, 1, 0, 0, 0};
  EXPECT_TRUE(std::equal(white.begin(), white.end(), mesh.colors.begin()));
}

// Exporters name corners by v, v/vt, v//vn or v/vt/vn, and from the end;
// a given normal is used as it is.
TEST(LoadMesh, ReadsEveryKindOfCorner) {
  const TriangleMesh mesh = Load(
      std::string(kSquare) +
      "vt 0 0\nvn 0 1 0\nf 1//1 2/1/1 -2//-1\nf 1/1 3 4\n"
  );
  EXPECT_EQ(mesh.indices.size(), 6U);
  EXPECT_FLOAT_EQ(mesh.vertices[4], 1.0F);
  EXPECT_FLOAT_EQ(mesh.vertices[23], 1.0F);
}

// Faces take the colors of the material in force, which is what lets one
// mesh hold a black plate and its glowing bars.
TEST(LoadMesh, ColorsFacesByTheirMaterial) {
  TempDir dir;
  dir.Write(
      "parts.mtl",
      "newmtl plate\nKd 0.1 0.1 0.1\nnewmtl light bar\nKd 0 0 0\nKe 1 0 0\n"
  );
  const TriangleMesh mesh = LoadMesh(dir.Write(
      "mesh.obj",
      std::string("mtllib parts.mtl\n") + kSquare +
          "usemtl plate\nf 1 2 3\nusemtl light bar\nf 1 3 4\n"
  ));
  ASSERT_EQ(mesh.colors.size(), 6U * 6U);
  constexpr std::size_t kSecondFace = 18;  // its first float: 3 vertices in
  EXPECT_FLOAT_EQ(mesh.colors[0], 0.1F);
  EXPECT_FLOAT_EQ(mesh.colors[3], 0.0F);
  EXPECT_FLOAT_EQ(mesh.colors[kSecondFace], 0.0F);
  EXPECT_FLOAT_EQ(mesh.colors[kSecondFace + 3], 1.0F);
}

// A file that isn't there says so.
TEST(LoadMesh, ThrowsForAMissingFile) {
  EXPECT_THROW(LoadMesh("/no/such/mesh.obj"), MeshLoadError);
  EXPECT_THROW(Load("mtllib missing.mtl\n"), MeshLoadError);
}

// Bad numbers and names are refused with their line, not drawn as garbage.
TEST(LoadMesh, ThrowsForAMalformedLine) {
  EXPECT_THROW(Load("v 0 0\n"), MeshLoadError);
  EXPECT_THROW(Load(std::string(kSquare) + "usemtl\n"), MeshLoadError);
  EXPECT_THROW(Load(std::string(kSquare) + "f 1 2\n"), MeshLoadError);
  EXPECT_THROW(Load(std::string(kSquare) + "f 1 2 x\n"), MeshLoadError);
}

// An index outside the file's lists would read past them.
TEST(LoadMesh, ThrowsForAnIndexOutOfRange) {
  EXPECT_THROW(Load(std::string(kSquare) + "f 1 2 5\n"), MeshLoadError);
  EXPECT_THROW(Load(std::string(kSquare) + "f 0 1 2\n"), MeshLoadError);
  EXPECT_THROW(Load(std::string(kSquare) + "f 1//1 2 3\n"), MeshLoadError);
}

// A material must be defined before it's used, and a color belongs to one.
TEST(LoadMesh, ThrowsForAnUnknownMaterial) {
  EXPECT_THROW(Load("usemtl nothing\n"), MeshLoadError);
  TempDir dir;
  dir.Write("bad.mtl", "Kd 1 1 1\n");
  EXPECT_THROW(
      LoadMesh(dir.Write("mesh.obj", "mtllib bad.mtl\n")), MeshLoadError
  );
}

// A mesh with nothing to draw is a wrong file, not an invisible body.
TEST(LoadMesh, ThrowsForNoFaces) { EXPECT_THROW(Load(kSquare), MeshLoadError); }
