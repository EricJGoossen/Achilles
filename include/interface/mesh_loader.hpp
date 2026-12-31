// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Loads Wavefront `.obj` files as the meshes bodies are drawn as.

#pragma once

#include <filesystem>
#include <stdexcept>

#include "domain/geometry/mesh_library.hpp"

namespace achilles::interface {

// Thrown for anything wrong with a mesh file or its materials: an unreadable
// file, a malformed line, an index past the end, an unknown material, or no
// faces. The message names the file and line.
// Example: catch (const MeshLoadError& e) { std::cerr << e.what(); }
class MeshLoadError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Loads one `.obj` file, with the `.mtl` files it names. It reads vertices,
// normals, faces of any size (split as fans, so convex ones), and each
// material's diffuse color (`Kd`) and emission (`Ke`); everything else is
// skipped. A face without normals gets its own flat one, and one without a
// material is white.
//
// path: the `.obj` file, in meters.
// Returns: the mesh, valid.
// Throws: MeshLoadError for a bad file.
// Example: domain::geometry::TriangleMesh mesh = LoadMesh("chassis.obj");
domain::geometry::TriangleMesh LoadMesh(const std::filesystem::path& path);

}  // namespace achilles::interface
