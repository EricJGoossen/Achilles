// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The triangle meshes bodies are drawn as, beyond the unit shapes.
// Doc: docs/code/domain_geometry_mesh_library.md

#pragma once

#include <array>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace achilles::domain::geometry {

// A triangle mesh with its own colors: what a body with a `visual_mesh` is
// drawn as, in meters in its visual's frame. Unlike a unit shape it's drawn
// where it was modeled, centered on nothing.
// Example: TriangleMesh mesh = interface::LoadMesh("chassis.obj");
struct TriangleMesh {
  std::vector<float> vertices;         // interleaved position(3)/normal(3)
  std::vector<float> colors;           // per vertex: diffuse(3)/emission(3)
  std::vector<std::uint32_t> indices;  // 3 per triangle

  // What's wrong with its sizes or indices, or nothing.
  //
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = mesh.WhyInvalid()) { throw ...; }
  std::optional<std::string> WhyInvalid() const {
    if (indices.empty() || indices.size() % 3 != 0) {
      return "a mesh needs at least one whole triangle.";
    }
    if (vertices.size() % 6 != 0 || colors.size() != vertices.size()) {
      return "a mesh needs 6 floats of position and normal, and 6 of color, "
             "per vertex.";
    }
    for (const std::uint32_t index : indices) {
      if (index >= vertices.size() / 6) {
        return "a mesh's triangle names a vertex it doesn't have.";
      }
    }
    return std::nullopt;
  }
};

// Every mesh loaded, for the process. It only grows, and a mesh never moves or
// changes once added, so a camera can draw from it while another scene loads,
// and the GPU can cache by address.
// Example: std::uint32_t index = MeshLibrary::Get().Add(path, mesh);
class MeshLibrary {
 public:
  static constexpr std::size_t kCapacity = 256;  // meshes

  // The one library.
  static MeshLibrary& Get() {
    static MeshLibrary library;
    return library;
  }

  MeshLibrary() = default;
  ~MeshLibrary() = default;
  MeshLibrary(const MeshLibrary&) = delete;
  MeshLibrary& operator=(const MeshLibrary&) = delete;
  MeshLibrary(MeshLibrary&&) = delete;
  MeshLibrary& operator=(MeshLibrary&&) = delete;

  // Whether Add() has room for another mesh.
  bool IsFull() const { return Size() == kCapacity; }

  // How many meshes it holds.
  std::size_t Size() const { return size_.load(std::memory_order_acquire); }

  // Adds a mesh, unless the same one from the same source is already there.
  //
  // source: where it came from, such as its file.
  // mesh: the mesh.
  // Returns: its index.
  // Requires: the mesh is valid, and IsFull() is false.
  // Example: std::uint32_t index = library.Add(path.string(), mesh);
  std::uint32_t Add(const std::string& source, TriangleMesh mesh) {
    assert(!mesh.WhyInvalid() && "MeshLibrary: invalid mesh.");
    const std::scoped_lock lock(adding_);
    const std::size_t size = Size();
    for (std::size_t i = 0; i < size; ++i) {
      if (sources_.at(i) == source && meshes_.at(i).vertices == mesh.vertices &&
          meshes_.at(i).colors == mesh.colors &&
          meshes_.at(i).indices == mesh.indices) {
        return static_cast<std::uint32_t>(i);
      }
    }
    assert(size < kCapacity && "MeshLibrary: full.");
    sources_.at(size) = source;
    meshes_.at(size) = std::move(mesh);
    size_.store(size + 1, std::memory_order_release);
    return static_cast<std::uint32_t>(size);
  }

  // A mesh by index.
  //
  // index: what Add() returned.
  // Returns: the mesh.
  // Requires: index < Size().
  // Example: const TriangleMesh& mesh = library.At(index);
  const TriangleMesh& At(std::size_t index) const {
    assert(index < Size() && "MeshLibrary: no such mesh.");
    return meshes_.at(index);
  }

 private:
  std::array<std::string, kCapacity> sources_;  // where each came from
  std::array<TriangleMesh, kCapacity> meshes_;  // never moved once added
  std::atomic<std::size_t> size_ = 0;           // meshes added
  std::mutex adding_;                           // one Add() at a time
};

}  // namespace achilles::domain::geometry
