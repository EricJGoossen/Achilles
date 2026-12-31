// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An instanced, lit triangle mesh on the GPU.

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "util/gl/gl.hpp"

namespace achilles::util::gl {

// A lit, indexed triangle mesh on the GPU, drawn instanced: its geometry is
// uploaded once, and every copy drawn is one instance -- a model matrix and a
// color, uploaded together per draw -- so a draw costs one call per mesh,
// however many copies share it.
// Example: SolidMesh mesh(vertices, indices); mesh.Draw();
class SolidMesh {
 public:
  // Floats per instance: a model matrix, column-major (16), then rgb (3).
  static constexpr std::size_t kInstanceFloats = 19;

  // Uploads the mesh.
  //
  // vertices: interleaved position (3) and normal (3) per vertex.
  // indices: 3 per triangle.
  // colors: diffuse (3) and emission (3) per vertex, or empty for white
  //   that emits nothing.
  // Requires: a current GL context, and colors for every vertex or none.
  // Example: SolidMesh cube(geometry::UnitCube().vertices, indices, {});
  SolidMesh(
      std::span<const float> vertices,
      std::span<const std::uint32_t> indices,
      std::span<const float> colors
  );
  ~SolidMesh();

  SolidMesh(const SolidMesh&) = delete;
  SolidMesh& operator=(const SolidMesh&) = delete;
  SolidMesh(SolidMesh&& other) noexcept;
  SolidMesh& operator=(SolidMesh&& other) noexcept;

  // Replaces the instances Draw() draws.
  //
  // instances: kInstanceFloats per instance.
  // Example: mesh.SetInstances(batch);
  void SetInstances(std::span<const float> instances);
  // One instanced draw of every instance last set; nothing if none.
  //
  // Example: mesh.Draw();
  void Draw() const;

 private:
  GLuint vao_ = 0;              // its vertex array
  GLuint vbo_ = 0;              // its vertices and their colors
  GLuint ebo_ = 0;              // its indices
  GLuint instance_vbo_ = 0;     // its instances, kInstanceFloats each
  GLsizei index_count_ = 0;     // indices to draw
  GLsizei instance_count_ = 0;  // instances last set
};

}  // namespace achilles::util::gl
