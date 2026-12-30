// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A camera's window the example programs share: its image, flown by hand.

#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "display/controllers/fly_camera.hpp"
#include "display/views/camera/camera_view.hpp"
#include "display/window_set.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/sensing/camera.hpp"
#include "interface/attachments.hpp"
#include "interface/simulation.hpp"

namespace achilles::examples {

// A FlyCamera for `camera`, flying the joint it's attached to along the
// world's up. Its joint should carry nothing but the camera (each example's
// camera_mount).
//
// sim: the sim.
// camera: the camera, as Simulation::Attachments() lists it.
// Returns: the controller.
// Example: renderer.Control(window, FlyCameraFor(sim, camera));
inline display::FlyCamera FlyCameraFor(
    const interface::Simulation& sim,
    const interface::NamedAttachment<domain::sensing::Camera>& camera
) {
  namespace quantity = domain::attachment::quantity;
  return {
      sim.State<quantity::JointPosition>(camera.joint),
      sim.State<const quantity::WorldTransform>(camera.joint),
      camera.handle.Config().GetParams().body_from_sensor,
      {.up = sim.Up()}
  };
}

// Opens a window titled `title` on a camera's image, flown by its keys and
// mouse (display::FlyCamera): W/A/S/D to move, E/Q up and down, Shift for
// faster, a drag to look around. Throws std::invalid_argument if the scene
// has no such camera.
//
// Windows: what holds the windows: a display::Renderer, or anything with
//   its Attach and Control, such as a test's window set.
// windows: the windows to open it in.
// sim: the sim.
// name: the camera's name.
// title: the window's title.
// instance: which copy of the camera.
// Returns: the window.
// Example: AttachFlyingCamera(renderer, sim, "overhead_camera", "maze");
template <typename Windows>
display::WindowId AttachFlyingCamera(
    Windows& windows,
    const interface::Simulation& sim,
    std::string_view name,
    std::string_view title,
    std::size_t instance = 0
) {
  using Camera = domain::sensing::Camera;
  // Kept: a loop over std::get of the temporary itself would outlive it.
  const interface::AttachmentLists lists = sim.Attachments();
  for (const interface::NamedAttachment<Camera>& camera :
       std::get<interface::NamedAttachments<Camera>>(lists)) {
    if (camera.name == name && camera.instance == instance) {
      const display::WindowId window =
          windows.Attach(display::CameraView(camera.handle), title);
      windows.Control(window, FlyCameraFor(sim, camera));
      return window;
    }
  }
  throw std::invalid_argument(
      "no camera named '" + std::string(name) + "' to fly"
  );
}

}  // namespace achilles::examples
