// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The headless GPU context camera sensors render through; the `none` build
// throws.

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace achilles::util::gl {

// The GPU the camera sensors render through: one process-wide headless
// context (EGL, no window), made on first use and confined to the thread
// that steps the sim. It knows nothing of the sim or of any one camera: a
// camera hands over the meshes to draw, the instances of them it sees, and
// its own view and projection, already worked out, and gets an image back.
// What it keeps between calls -- each mesh uploaded once, render targets
// pooled by size, each camera's readback buffers -- is a cache.
//
// GL-free on purpose: this header declares, src/util/gl/gpu_egl.cpp defines
// (ACHILLES_WITH_GPU), and gpu_none.cpp stands in without a GPU, where
// WhyUnavailable() says so.

// Starts the process's one headless GPU context (EGL, no window) on the
// calling thread the first time, and says why it can't: no usable device or
// driver, or a build without one (gpu_none.cpp). Nothing else here may be
// called unless this is empty; Simulation::Init checks it for any scene with a
// camera.
//
// Returns: why there's no GPU, or nothing.
// Example: if (auto why = gl::WhyUnavailable()) { throw ...; }
std::optional<std::string> WhyUnavailable();

// Lets go of the context if the calling thread holds it, so that whichever
// thread renders next can take it: only one can hold it at a time.
//
// Example: gl::ReleaseContext();  // checked here, stepped on another thread
void ReleaseContext();

// One mesh to draw. Uploaded on first use and cached by its vertex data's
// address, so it must stay alive and unchanged for the process.
// Example: gl::MeshData cube{geometry::UnitCube().vertices, ...};
struct MeshData {
  std::span<const float> vertices;         // interleaved position(3)/normal(3)
  std::span<const std::uint32_t> indices;  // 3 per triangle
  // Per vertex, diffuse(3)/emission(3); empty for white, giving no light.
  std::span<const float> colors;
};

// One copy of a mesh in the image.
// Example: gl::Instance{.model = world_from_mesh, .rgb = {1, 0, 0}, .mesh = 0};
struct Instance {
  std::array<float, 16> model{};  // mesh to world, column-major
  std::array<float, 3> rgb{};     // its color, times its mesh's own
  std::uint32_t mesh = 0;         // which of Render()'s meshes
};

// One camera's draw: where it looks from and how it projects, both column-major
// and in GL's own conventions (eye looking down -Z, clip space in [-1, 1]).
// Example: gl::CameraView{.view = v, .projection = p, .width = 640, ...};
struct CameraView {
  std::array<float, 16> view{};        // world to eye
  std::array<float, 16> projection{};  // eye to clip
  std::uint32_t width = 0;             // px
  std::uint32_t height = 0;            // px
  std::array<float, 3> background{};   // rgb where nothing is hit
};

// Draws `instances` of `meshes` into the render target pooled for the image's
// size, then starts reading it back into the buffers kept for camera `key`;
// Readback() collects it. Each mesh is uploaded once and cached.
//
// key: the camera's random stream, unique per camera instance.
// view: where it looks from, how it projects, and the image size.
// meshes: every mesh an instance can name.
// instances: what it sees.
// Requires: WhyUnavailable() is empty, and every instance names a mesh in
//   `meshes`.
// Example: gl::Render(stream, view, meshes, instances);
void Render(
    std::uint64_t key,
    const CameraView& view,
    std::span<const MeshData> meshes,
    std::span<const Instance> instances
);

// Copies camera `key`'s image out, rows top to bottom. Pipelined, it copies the
// image of the Render() before the last one, which is long finished, so it
// never waits on the GPU at the cost of one sample's latency. Writes nothing
// when it returns false.
//
// key: the camera's random stream.
// pipelined: whether to take the previous Render() instead of waiting.
// rgb: (out) 3 bytes per pixel.
// depth: (out) m along the view axis, +inf where nothing was hit.
// Returns: whether an image was written; false pipelined before a second
//   Render().
// Example: if (gl::Readback(stream, true, rgb, depth)) { ... }
bool Readback(
    std::uint64_t key,
    bool pipelined,
    std::span<std::uint8_t> rgb,
    std::span<float> depth
);

}  // namespace achilles::util::gl
