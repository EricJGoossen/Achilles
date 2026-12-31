// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Defines util/gl/gpu.hpp for a build without a GPU (ACHILLES_WITH_GPU=OFF).

#include <cassert>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

#include "util/gl/gpu.hpp"

// The camera sensors' GPU in a build without one (ACHILLES_WITH_GPU=OFF):
// WhyUnavailable() says so, and Simulation::Init refuses a scene with a
// camera, so nothing else here is ever reached.
namespace achilles::util::gl {

std::optional<std::string> WhyUnavailable() {
  return "a camera sensor needs the GPU, and this build has none "
         "(ACHILLES_WITH_GPU=OFF).";
}

void ReleaseContext() {}

namespace {

// Never reached: Simulation::Init refuses a scene with a camera first.
//
// Requires: never called.
// Example: NoGpu();
void NoGpu() { assert(false && "camera GPU used in a build without one."); }

}  // namespace

void Render(
    std::uint64_t /*key*/,
    const CameraView& /*view*/,
    std::span<const MeshData> /*meshes*/,
    std::span<const Instance> /*instances*/
) {
  NoGpu();
}

bool Readback(
    std::uint64_t /*key*/,
    bool /*pipelined*/,
    std::span<std::uint8_t> /*rgb*/,
    std::span<float> /*depth*/
) {
  NoGpu();
  return false;
}

}  // namespace achilles::util::gl
