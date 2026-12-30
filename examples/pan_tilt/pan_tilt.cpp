// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The pan-tilt example: the two-joint arm swinging under gravity, watched
// by a camera on a pan-tilt rig (rig.arow): the camera sensor's own demo, so
// both of what it outputs, each in its own window -- its color image
// (display::CameraView) and its depth (display::DepthView) -- both bound to
// the camera's one handle. Either window flies the camera
// (display::FlyCamera): W/A/S/D to move, E/Q up and down, Shift for faster,
// a drag to look around -- setting the pose of the rig's tilt joint, which
// carries nothing but the camera, outright. Closing the windows ends the
// run.
//
// Usage: pan_tilt <pan_tilt.arow> <sim_config.yaml> [--headless]
//                 [--seconds N]
// Headless runs print how many frames the camera has captured, and their
// size, once per simulated second instead, for N seconds (default 10).
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <span>
#include <string>
#include <string_view>

#include "../shared/flying_camera.hpp"
#include "../shared/real_time.hpp"
#include "display/renderer.hpp"
#include "display/views/camera/depth_view.hpp"
#include "domain/sensing/camera.hpp"
#include "interface/attachments.hpp"
#include "interface/simulation.hpp"

namespace {

using achilles::domain::sensing::Camera;
using achilles::interface::Simulation;

constexpr float kDt = 0.002F;  // s per tick

// The command line, as ParseArgs reads it.
// Example: Args args; if (!ParseArgs(argc, argv, args)) { return 1; }
struct Args {
  std::string arow_path;    // the scene
  std::string config_path;  // the sim config
  bool headless = false;    // print instead of opening windows
  float seconds = 0.0F;     // s to run; 0: until stopped
};

// Reads the command line (the usage line above); a headless run with no
// --seconds gets a default.
//
// argc: the argument count.
// argv: the arguments.
// args: (out) what they say.
// Returns: false for a malformed command line.
// Example: if (!ParseArgs(argc, argv, args)) { return 1; }
bool ParseArgs(int argc, char** argv, Args& args) {
  const std::span<char*> argv_span(argv, static_cast<std::size_t>(argc));
  if (argv_span.size() < 3) {
    return false;
  }
  args.arow_path = argv_span[1];
  args.config_path = argv_span[2];
  for (std::size_t i = 3; i < argv_span.size(); ++i) {
    const std::string_view arg = argv_span[i];
    if (arg == "--headless") {
      args.headless = true;
    } else if (arg == "--seconds" && i + 1 < argv_span.size()) {
      args.seconds = std::strtof(argv_span[++i], nullptr);
    } else {
      return false;
    }
  }
  if (args.headless && args.seconds <= 0.0F) {
    args.seconds = 10.0F;
  }
  return true;
}

// Runs the rig in real time, the camera's color and depth in a window each, or
// headless for args.seconds, printing the frames captured once per simulated
// second.
//
// args: the command line.
// Returns: the exit code.
// Example: return Run(args);
int Run(const Args& args) {
  Simulation sim;
  sim.LoadArowFile(args.arow_path);
  sim.LoadConfigFile(args.config_path);
  sim.Init();
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  const auto camera =
      std::get<achilles::interface::NamedAttachments<Camera>>(sim.Attachments())
          .front();

  float sim_time = 0.0F;
  float next_report = 0.0F;
  const auto tick = [&] {
    sim.Step(kDt);
    sim_time += kDt;
    if (args.headless && sim_time >= next_report) {
      const auto frame = camera.handle.Read();
      std::cout << std::fixed << std::setprecision(1) << "t=" << std::setw(5)
                << sim_time << "s  frames: " << frame.sequence
                << "  size: " << frame.value.width << "x" << frame.value.height
                << '\n';
      next_report += 1.0F;
    }
    return true;
  };

  if (args.headless) {
    while (sim_time < args.seconds) {
      if (!tick()) {
        return 1;
      }
    }
    return 0;
  }

  // Real time, with the camera's color image and depth, each flying it.
  achilles::examples::RunInRealTime(
      "Achilles: pan-tilt camera",
      kDt,
      [&](achilles::display::Renderer& renderer) {
        achilles::examples::AttachFlyingCamera(
            renderer, sim, "rig_camera", "Rig camera"
        );
        renderer.Control(
            renderer.Attach(
                achilles::display::DepthView(camera.handle), "Rig camera depth"
            ),
            achilles::examples::FlyCameraFor(sim, camera)
        );
      },
      tick,
      [&] { return args.seconds > 0.0F && sim_time >= args.seconds; }
  );
  return 0;
}

}  // namespace

// Parses the command line and runs, printing the usage or any error.
//
// argc: the argument count.
// argv: the arguments.
// Returns: 0, or 1 for bad usage or an error.
// Example: pan_tilt scene.arow sim_config.yaml --headless
int main(int argc, char** argv) {
  Args args;
  if (!ParseArgs(argc, argv, args)) {
    std::cerr << "usage: pan_tilt <pan_tilt.arow> <sim_config.yaml> "
                 "[--headless] [--seconds N]\n";
    return 1;
  }
  try {
    return Run(args);
  } catch (const std::exception& e) {
    std::cerr << "pan_tilt: " << e.what() << '\n';
    return 1;
  }
}
