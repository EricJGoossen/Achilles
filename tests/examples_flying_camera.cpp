// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers examples/shared/flying_camera.hpp: FlyCameraFor makes a camera a
// FlyCamera over the joint it's on, flying along the world's up, and
// AttachFlyingCamera opens a window on a camera with one riding it -- here
// in a WindowSet, which needs no screen, standing in for the Renderer.
#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "../examples/shared/flying_camera.hpp"
#include "display/contract/input.hpp"
#include "display/controllers/fly_camera.hpp"
#include "display/views/camera/camera_view.hpp"
#include "display/window_set.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/sensing/camera.hpp"
#include "interface/attachments.hpp"
#include "interface/simulation.hpp"

using achilles::display::CameraView;
using achilles::display::FlyCamera;
using achilles::display::Input;
using achilles::display::Key;
using achilles::display::WindowId;
using achilles::display::WindowSet;
using achilles::domain::sensing::Camera;
using achilles::examples::AttachFlyingCamera;
using achilles::examples::FlyCameraFor;
using achilles::interface::NamedAttachments;
using achilles::interface::Simulation;

namespace {

// The two_joint_arm scene, loaded and stepped once so its poses are worked
// out.
void LoadArm(Simulation& sim) {
  const std::string dir =
      std::string(ACHILLES_SOURCE_DIR) + "/examples/two_joint_arm/";
  sim.LoadArowFile(dir + "two_joint_arm.arow");
  sim.LoadConfigFile(dir + "sim_config.yaml");
  sim.Init(1);
  sim.Step(0.002F);
}

// A Renderer's Attach and Control over a WindowSet, which opens no screen.
struct HeadlessWindows {
  WindowSet set;  // the windows

  template <typename D>
  WindowId Attach(D display, std::string_view title) {
    return set.Add(std::move(display), title);
  }
  template <typename C>
  bool Control(WindowId id, C controller) {
    return set.Control(id, std::move(controller));
  }
};

}  // namespace

// W held flies the camera's own joint forward along where the camera looks,
// moving nothing else: the camera rig's mount carries only the camera.
TEST(FlyCameraFor, FliesTheJointTheCameraIsOn) {
  Simulation sim;
  LoadArm(sim);
  const auto cameras = std::get<NamedAttachments<Camera>>(sim.Attachments());
  ASSERT_FALSE(cameras.empty());
  const auto& camera = cameras.front();
  auto flyer = FlyCameraFor(sim, camera);
  EXPECT_FLOAT_EQ(flyer.settings.up.Z(), sim.Up().Z());

  namespace quantity = achilles::domain::attachment::quantity;
  const auto mount = sim.State<const quantity::JointPosition>(camera.joint);
  const auto before = mount.Read().Translation();
  Input input;
  input.seconds = 1.0F;
  input.focused = true;
  input.keys_held[static_cast<std::size_t>(Key::kW)] = true;
  flyer.Feed(input);
  flyer.ApplyWrites();
  EXPECT_NEAR(
      (mount.Read().Translation() - before).Norm(), flyer.settings.speed, 1e-3F
  );
}

// The window shows the camera's image and has a FlyCamera riding it: what
// every example's camera window is.
TEST(AttachFlyingCamera, OpensACameraWindowWithAFlyCameraOnIt) {
  Simulation sim;
  LoadArm(sim);
  HeadlessWindows windows;
  const WindowId window =
      AttachFlyingCamera(windows, sim, "arm_camera", "Arm camera");
  EXPECT_NE(windows.set.Find<CameraView>(window), nullptr);
  EXPECT_NE(windows.set.FindController<FlyCamera>(window), nullptr);
}

// A camera the scene doesn't have, by name or by copy, opens nothing.
TEST(AttachFlyingCamera, ThrowsForACameraTheSceneDoesntHave) {
  Simulation sim;
  LoadArm(sim);
  HeadlessWindows windows;
  EXPECT_THROW(
      (void)AttachFlyingCamera(windows, sim, "no_such_camera", "x"),
      std::invalid_argument
  );
  EXPECT_THROW(
      (void)AttachFlyingCamera(windows, sim, "arm_camera", "x", 3),
      std::invalid_argument
  );
  EXPECT_EQ(windows.set.Size(), 0U);
}
