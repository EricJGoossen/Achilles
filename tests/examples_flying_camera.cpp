// Covers examples/shared/flying_camera.hpp's FlyCameraFor: a camera from
// Simulation::Attachments() made a FlyCamera over the joint it's on, flying
// along the world's up. AttachFlyingCamera needs a window, so it's left to
// the examples themselves.
#include <gtest/gtest.h>

#include <cstddef>
#include <string>

#include "../examples/shared/flying_camera.hpp"
#include "display/contract/input.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/sensing/camera.hpp"
#include "interface/attachments.hpp"
#include "interface/simulation.hpp"

using achilles::display::Input;
using achilles::display::Key;
using achilles::domain::sensing::Camera;
using achilles::examples::FlyCameraFor;
using achilles::interface::NamedAttachments;
using achilles::interface::Simulation;

// W held flies the camera's own joint forward along where the camera looks,
// moving nothing else: the camera rig's mount carries only the camera.
TEST(FlyCameraFor, FliesTheJointTheCameraIsOn) {
  const std::string dir =
      std::string(ACHILLES_SOURCE_DIR) + "/examples/two_joint_arm/";
  Simulation sim;
  sim.LoadArowFile(dir + "two_joint_arm.arow");
  sim.LoadConfigFile(dir + "sim_config.yaml");
  sim.Init(1);
  sim.Step(0.002F);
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
