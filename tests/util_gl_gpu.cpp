// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::gl's camera GPU: whether it's there, and a render read back.
// Built either way: without the GPU, WhyUnavailable must say so.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "achilles/build_config.hpp"
#include "domain/geometry/unit_meshes.hpp"
#include "util/gl/gpu.hpp"

using achilles::util::gl::CameraView;
using achilles::util::gl::Instance;
using achilles::util::gl::MeshData;
using achilles::util::gl::Readback;
using achilles::util::gl::Render;
using achilles::util::gl::WhyUnavailable;

namespace {

constexpr std::uint32_t kSize = 16;  // px each way

// Column-major identity.
constexpr std::array<float, 16> kIdentity = {
    1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1
};

}  // namespace

// Without the GPU built there's always a reason; with it, either it starts or
// it says why not -- never both.
TEST(GpuAvailability, SaysWhyWhenUnavailable) {
  const std::optional<std::string> why = WhyUnavailable();
  if constexpr (!achilles::kWithGpu) {
    EXPECT_TRUE(why.has_value());
  } else if (why.has_value()) {
    EXPECT_FALSE(why->empty());
  }
}

// A key never rendered reads back nothing.
TEST(GpuReadback, AnUnrenderedKeyReadsNothing) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  std::vector<std::uint8_t> rgb(std::size_t{kSize} * kSize * 3);
  std::vector<float> depth(std::size_t{kSize} * kSize);
  EXPECT_FALSE(Readback(0xDEAD, false, rgb, depth));
}

// An orthographic view of a cube filling the middle: its color in the
// middle, the background at the corners; a pipelined read gets the render
// before, and the right size is required.
TEST(GpuRender, RendersAndReadsBackAnImage) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  const auto cube = achilles::domain::geometry::UnitCube();
  const std::array<MeshData, 1> meshes = {MeshData{cube.vertices, cube.indices}
  };
  // The cube half the view across, 3 m ahead of the eye (down its -z).
  Instance instance;
  instance.model = {0.5F, 0, 0, 0, 0, 0.5F, 0, 0, 0, 0, 0.5F, 0, 0, 0, -3, 1};
  instance.rgb = {1.0F, 0.0F, 0.0F};
  CameraView view;
  view.view = kIdentity;
  // Orthographic, x and y in [-1, 1], z in [-10, -0.1].
  view.projection = {
      1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -2.0F / 9.9F, 0, 0, 0, -10.1F / 9.9F, 1
  };
  view.width = kSize;
  view.height = kSize;
  view.background = {0.0F, 0.0F, 1.0F};
  Render(7, view, meshes, std::span(&instance, 1));
  std::vector<std::uint8_t> rgb(std::size_t{kSize} * kSize * 3);
  std::vector<float> depth(std::size_t{kSize} * kSize);
  ASSERT_TRUE(Readback(7, false, rgb, depth));
  const std::size_t middle = ((kSize / 2) * kSize) + (kSize / 2);
  EXPECT_GT(rgb[3 * middle], rgb[(3 * middle) + 2]);
  EXPECT_NEAR(depth[middle], 2.5F, 0.05F);
  EXPECT_GT(rgb[2], rgb[0]);  // a corner: background blue
  std::vector<std::uint8_t> small(3);
  std::vector<float> small_depth(1);
  EXPECT_FALSE(Readback(7, false, small, small_depth));
}

// A sim may be built on one thread and stepped on another: once released, the
// context goes to the thread that renders. Run in a process of its own, which
// that thread's hold on it can't outlive.
TEST(GpuThread, RendersOnAnotherThreadOnceReleased) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  const auto render_elsewhere = [] {
    CameraView view;
    view.view = kIdentity;
    view.projection = kIdentity;
    view.width = kSize;
    view.height = kSize;
    bool read = false;
    achilles::util::gl::ReleaseContext();
    std::thread([&] {
      std::vector<std::uint8_t> rgb(std::size_t{kSize} * kSize * 3);
      std::vector<float> depth(std::size_t{kSize} * kSize);
      Render(8, view, {}, {});
      read = Readback(8, false, rgb, depth);
    }).join();
    std::_Exit(read ? 0 : 1);
  };
  EXPECT_EXIT(render_elsewhere(), testing::ExitedWithCode(0), "");
}
