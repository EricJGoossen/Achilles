// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::sensing::Camera: its settings' checks, its pinhole's
// forward model, what it gathers of each body it sees, and -- where this
// build has a GPU -- the image it renders. A small BasicCamera keeps each
// test's state small.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>

#include "achilles/build_config.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/geometry/mesh_library.hpp"
#include "domain/geometry/visual_shape.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/spatial/transform.hpp"
#include "util/gl/gpu.hpp"

using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::geometry::MeshCode;
using achilles::domain::geometry::MeshLibrary;
using achilles::domain::geometry::TriangleMesh;
using achilles::domain::sensing::BasicCamera;
using achilles::domain::sensing::Camera;
using achilles::domain::sensing::CameraFrame;
using achilles::domain::sensing::kCameraMaxInstances;

namespace {

using SmallCamera = BasicCamera<64, 48>;
using Vector3 = achilles::domain::math::Vector3<float>;
using Transform = achilles::domain::spatial::Transform<float>;
using Scalar = achilles::domain::math::Scalar<float>;

SmallCamera::Params Small() {
  SmallCamera::Params params;
  params.width = 64;
  params.height = 48;
  params.pipelined = false;
  return params;
}

// A body at `at` with a box of half-extents `half`, its frame at the box's
// bottom, colored `rgb`.
void See(
    const SmallCamera& camera,
    SmallCamera::State* state,
    const Vector3& at,
    float half,
    const Vector3& rgb,
    float shape = 0.0F
) {
  camera.Observe(
      AttachmentTick{},
      Transform::Identity(),
      Transform(at, achilles::domain::math::Quaternion<float>::Identity()),
      Transform::Identity(),
      Vector3(half, half, half),
      rgb,
      Scalar(shape),
      state
  );
}

}  // namespace

// Each setting out of range is refused with its own reason: a scene's typo
// fails at Init, not as a black image.
TEST(CameraParams, RefusesEachOutOfRangeSetting) {
  EXPECT_FALSE(SmallCamera::WhyInvalid(Small()).has_value());
  SmallCamera::Params wide = Small();
  wide.width = 65;
  EXPECT_TRUE(SmallCamera::WhyInvalid(wide).has_value());
  SmallCamera::Params fov = Small();
  fov.horizontal_fov = 3.5F;
  EXPECT_TRUE(SmallCamera::WhyInvalid(fov).has_value());
  SmallCamera::Params focal = Small();
  focal.fx = -1.0F;
  EXPECT_TRUE(SmallCamera::WhyInvalid(focal).has_value());
  SmallCamera::Params depth = Small();
  depth.far = depth.near;
  EXPECT_TRUE(SmallCamera::WhyInvalid(depth).has_value());
}

// The hosted camera takes a RealSense's 1280 x 800 color image, and nothing
// larger.
TEST(CameraParams, HasRoomForARealsense) {
  Camera::Params params;
  params.width = 1280;
  params.height = 800;
  EXPECT_FALSE(Camera::WhyInvalid(params).has_value());
  params.width = 1281;
  EXPECT_TRUE(Camera::WhyInvalid(params).has_value());
}

// Constructing one from invalid params is a bug the checks above prevent.
TEST(CameraParams, DiesConstructedFromInvalidParams) {
  SmallCamera::Params bad = Small();
  bad.height = 0;
  EXPECT_DEATH(SmallCamera(AttachmentOptions{}, bad), "invalid params");
}

// Straight ahead lands mid-image; left and up land left and up of it: the
// one forward model the renderer and any reader share.
TEST(CameraImagePoint, MapsSensorPointsOntoTheImage) {
  const SmallCamera camera(AttachmentOptions{}, Small());
  const auto center = camera.ImagePoint(Vector3(2.0F, 0.0F, 0.0F));
  EXPECT_FLOAT_EQ(center[0], 0.5F);
  EXPECT_FLOAT_EQ(center[1], 0.5F);
  const auto up_left = camera.ImagePoint(Vector3(2.0F, 0.5F, 0.5F));
  EXPECT_LT(up_left[0], 0.5F);
  EXPECT_LT(up_left[1], 0.5F);
}

// A calibration's intrinsics go in and come back out, a point on the optical
// axis lands on the principal point -- counted from the first pixel's center,
// half a pixel in from the edge ImagePoint counts from -- and one 0.1 m right
// of it at 2 m lands fx * 0.1 / 2 px further.
TEST(CameraIntrinsics, SetThePinholeInPixels) {
  SmallCamera::Params params = Small();
  params.fx = 40.0F;
  params.fy = 42.0F;
  params.cx = 30.0F;
  params.cy = 26.0F;
  const SmallCamera camera(AttachmentOptions{}, params);
  const auto k = camera.GetIntrinsics();
  EXPECT_NEAR(k.fx, 40.0F, 1e-4F);
  EXPECT_NEAR(k.fy, 42.0F, 1e-4F);
  EXPECT_NEAR(k.cx, 30.0F, 1e-4F);
  EXPECT_NEAR(k.cy, 26.0F, 1e-4F);
  const auto center = camera.ImagePoint(Vector3(2.0F, 0.0F, 0.0F));
  EXPECT_NEAR(center[0] * 64.0F, 30.5F, 1e-4F);
  EXPECT_NEAR(center[1] * 48.0F, 26.5F, 1e-4F);
  const auto right = camera.ImagePoint(Vector3(2.0F, -0.1F, 0.0F));
  EXPECT_NEAR(right[0] * 64.0F, 32.5F, 1e-4F);
}

// Without them the field of view sets the pinhole: 90 degrees across puts the
// focal length at half the width, square pixels, centered between the middle
// two pixels.
TEST(CameraIntrinsics, ComeFromTheFieldOfViewWhenUnset) {
  const auto k = SmallCamera(AttachmentOptions{}, Small()).GetIntrinsics();
  EXPECT_NEAR(k.fx, 32.0F, 1e-4F);
  EXPECT_NEAR(k.fy, 32.0F, 1e-4F);
  EXPECT_NEAR(k.cx, 31.5F, 1e-4F);
  EXPECT_NEAR(k.cy, 23.5F, 1e-4F);
}

// A body with no extents is unseen; a box is one mesh and a cylinder two
// (its stripe); a body with no color is given one.
TEST(CameraObserve, GathersEachSeenBodysMeshes) {
  const SmallCamera camera(AttachmentOptions{}, Small());
  auto state = std::make_unique<SmallCamera::State>();
  See(camera, state.get(), Vector3(1, 0, 0), 0.0F, Vector3(1, 0, 0));
  EXPECT_EQ(state->seen_count, 0U);
  See(camera, state.get(), Vector3(1, 0, 0), 0.5F, Vector3(1, 0, 0));
  EXPECT_EQ(state->seen_count, 1U);
  See(camera, state.get(), Vector3(1, 0, 0), 0.5F, Vector3(0, 0, 0), 2.0F);
  EXPECT_EQ(state->seen_count, 3U);
  const auto& rgb = state->seen[1].rgb;
  EXPECT_GT(rgb[0] + rgb[1] + rgb[2], 0.0F);
}

// A mesh is drawn where it was modeled, unlike a unit shape, after the unit
// shapes, and in its own colors when the body gives none.
TEST(CameraObserve, SeesAMeshWhereItWasModeled) {
  const SmallCamera camera(AttachmentOptions{}, Small());
  auto state = std::make_unique<SmallCamera::State>();
  See(camera, state.get(), Vector3(1, 2, 3), 1.0F, Vector3(0, 0, 0), MeshCode(5)
  );
  ASSERT_EQ(state->seen_count, 1U);
  const auto& seen = state->seen[0];
  EXPECT_EQ(seen.mesh, 9U);
  EXPECT_FLOAT_EQ(seen.model[13], 2.0F);
  EXPECT_FLOAT_EQ(seen.rgb[0], 1.0F);
  EXPECT_FLOAT_EQ(seen.rgb[2], 1.0F);
}

// More meshes than a camera holds is a bug Simulation::Init prevents.
TEST(CameraObserve, DiesSeeingMoreThanItCanHold) {
  const SmallCamera camera(AttachmentOptions{}, Small());
  auto state = std::make_unique<SmallCamera::State>();
  EXPECT_DEATH(
      {
        for (std::size_t i = 0; i <= kCameraMaxInstances; ++i) {
          See(camera, state.get(), Vector3(1, 0, 0), 0.5F, Vector3(1, 0, 0));
        }
      },
      "kCameraMaxInstances"
  );
}

// An off-center principal point shifts the render as it does ImagePoint: a box
// straight ahead is drawn around (cx, cy), and no longer mid-image.
TEST(CameraRead, RendersAroundItsPrincipalPoint) {
  if constexpr (!achilles::kWithGpu) {
    GTEST_SKIP() << "no GPU in this build";
  }
  if (const std::optional<std::string> why =
          achilles::util::gl::WhyUnavailable()) {
    GTEST_SKIP() << *why;
  }
  SmallCamera::Params params = Small();
  params.cx = 12.0F;
  params.cy = 36.0F;
  const SmallCamera camera(AttachmentOptions{}, params);
  auto state = std::make_unique<SmallCamera::State>();
  See(camera, state.get(), Vector3(2.0F, -0.1F, 0.0F), 0.1F, Vector3(1, 0, 0));
  CameraFrame frame;
  camera.Read(
      AttachmentTick{.stream = 8}, Transform::Identity(), state.get(), &frame
  );
  const auto& image = state->images[frame.image];
  EXPECT_NEAR(image.depth[(36U * 64U) + 12U], 1.9F, 0.02F);
  EXPECT_TRUE(std::isinf(image.depth[(24U * 64U) + 32U]));
}

// A box straight ahead renders its color mid-image at its near face's
// depth, with nothing but background in the corners. Needs the GPU.
TEST(CameraRead, RendersWhatItSees) {
  if constexpr (!achilles::kWithGpu) {
    GTEST_SKIP() << "no GPU in this build";
  }
  if (const std::optional<std::string> why =
          achilles::util::gl::WhyUnavailable()) {
    GTEST_SKIP() << *why;
  }
  const SmallCamera camera(AttachmentOptions{}, Small());
  auto state = std::make_unique<SmallCamera::State>();
  // Its center 2 m ahead, its near face at 1.5 m.
  See(camera, state.get(), Vector3(2.0F, -0.5F, 0.0F), 0.5F, Vector3(1, 0, 0));
  CameraFrame frame;
  camera.Read(
      AttachmentTick{.stream = 7}, Transform::Identity(), state.get(), &frame
  );
  ASSERT_EQ(frame.width, 64U);
  const auto& image = state->images[frame.image];
  const std::size_t center = (24U * 64U) + 32U;
  EXPECT_NEAR(image.depth[center], 1.5F, 0.02F);
  EXPECT_GT(image.rgb[3 * center], image.rgb[(3 * center) + 2]);
  EXPECT_TRUE(std::isinf(image.depth[0]));
}

// A library mesh renders too, and its emission shows on a face turned away
// from the light. Needs the GPU.
TEST(CameraRead, RendersALibraryMeshAndItsGlow) {
  if constexpr (!achilles::kWithGpu) {
    GTEST_SKIP() << "no GPU in this build";
  }
  if (const std::optional<std::string> why =
          achilles::util::gl::WhyUnavailable()) {
    GTEST_SKIP() << *why;
  }
  // A black triangle facing the camera, giving off green.
  const TriangleMesh mesh = {
      .vertices = {0, -4, -4, -1, 0, 0, 0, 4, -4, -1, 0, 0, 0, 0, 4, -1, 0, 0},
      .colors = {0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0},
      .indices = {0, 1, 2}
  };
  const float code = MeshCode(MeshLibrary::Get().Add("glow", mesh));
  const SmallCamera camera(AttachmentOptions{}, Small());
  auto state = std::make_unique<SmallCamera::State>();
  See(camera, state.get(), Vector3(2, 0, 0), 1.0F, Vector3(0, 0, 0), code);
  CameraFrame frame;
  camera.Read(
      AttachmentTick{.stream = 8}, Transform::Identity(), state.get(), &frame
  );
  ASSERT_EQ(frame.width, 64U);
  const auto& image = state->images[frame.image];
  const std::size_t center = (24U * 64U) + 32U;
  EXPECT_NEAR(image.depth[center], 2.0F, 0.02F);
  EXPECT_EQ(image.rgb[(3 * center) + 1], 255);
  EXPECT_EQ(image.rgb[3 * center], 0);
}
