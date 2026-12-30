// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The double pendulum demo: the two-joint arm (two_joint_arm.arow) let go
// to swing under gravity, with nothing driving it. Its motion is chaotic --
// two runs a hair apart soon look nothing alike -- so what it shows off is
// the integrator: RK4 at a 2 ms step keeps the swing going essentially
// indefinitely, without visibly bleeding energy, where a cruder scheme
// slowly damps it out.
//
// It watches the arm through its camera, and plots what makes the motion
// chaotic: both joints' angles on one plot and both joints' rates on
// another, from the arm's truth sensors (shoulder_angle.arow and the rest).
// The camera can be flown, with its window focused: W/A/S/D to move, E/Q up
// and down, Shift for faster, and a drag to look around
// (display::FlyCamera, which sets its welded mount's pose outright), as
// every example's camera can.
//
// Usage: two_joint_arm <two_joint_arm.arow> <sim_config.yaml> [--headless]
//                      [--seconds N] [--integrator NAME]
// (scripts/run-double-pendulum.sh passes this folder's files). Headless runs
// print both angles once per simulated second instead, for N seconds
// (default 20). --integrator picks another integrator to compare (see
// algorithms/step_lists.hpp for their names).
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "../shared/flying_camera.hpp"
#include "../shared/real_time.hpp"
#include "display/renderer.hpp"
#include "display/views/reading_view.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/integrator.hpp"
#include "interface/simulation.hpp"

namespace {

using achilles::interface::Simulation;
namespace truth = achilles::interface::truth;

constexpr float kDt = 0.002F;

// The command line, as ParseArgs reads it.
// Example: Args args; if (!ParseArgs(argc, argv, args)) { return 1; }
struct Args {
  std::string arow_path;    // the scene
  std::string config_path;  // the sim config
  bool headless = false;    // print instead of opening windows
  float seconds = 0.0F;     // s to run; 0: until stopped
  // The integrator to run.
  Simulation::Integrator integrator = Simulation::Integrator::kRungeKutta4;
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
    } else if (arg == "--integrator" && i + 1 < argv_span.size()) {
      const std::optional<Simulation::Integrator> integrator =
          achilles::interface::IntegratorFromName(argv_span[++i]);
      if (!integrator.has_value()) {
        return false;
      }
      args.integrator = *integrator;
    } else {
      return false;
    }
  }
  if (args.headless && args.seconds <= 0.0F) {
    args.seconds = 20.0F;
  }
  return true;
}

// A revolute joint's angle about its own X, read from its position.
//
// sensor: the joint's position truth sensor.
// Returns: the angle, in rad.
// Example: float shoulder_angle = AngleOf(shoulder);
float AngleOf(
    const achilles::interface::SensorHandle<truth::JointPosition>& sensor
) {
  return sensor.Read().value.Rotation().Log().X();
}

// Runs the arm on args.integrator in real time, with its camera and plots, or
// headless for args.seconds, printing both angles once per simulated second.
//
// args: the command line.
// Returns: the exit code.
// Example: return Run(args);
int Run(const Args& args) {
  Simulation sim;
  sim.LoadArowFile(args.arow_path);
  sim.LoadConfigFile(args.config_path);
  sim.Init();
  sim.SetIntegrator(args.integrator);
  const auto shoulder = sim.Sensor<truth::JointPosition>("shoulder_angle");
  const auto elbow = sim.Sensor<truth::JointPosition>("elbow_angle");

  float sim_time = 0.0F;
  float next_report = 0.0F;
  const auto tick = [&] {
    sim.Step(kDt);
    sim_time += kDt;
    if (args.headless && sim_time >= next_report) {
      std::cout << std::fixed << std::setprecision(3) << "t=" << std::setw(6)
                << sim_time << "s  shoulder=" << std::setw(7)
                << AngleOf(shoulder) << " rad  elbow=" << std::setw(7)
                << AngleOf(elbow) << " rad\n";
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

  // Real time, with the arm through its camera, and both joints' angles and
  // rates, each pair on one plot.
  achilles::examples::RunInRealTime(
      "Achilles: double pendulum",
      kDt,
      [&](achilles::display::Renderer& renderer) {
        using achilles::display::ReadingView;
        using achilles::display::MotionChannel;
        using achilles::display::PoseChannel;
        achilles::examples::AttachFlyingCamera(
            renderer, sim, "arm_camera", "Arm camera"
        );
        renderer.Attach(
            ReadingView<truth::JointPosition, 2>(
                {shoulder, elbow},
                {.channels = {PoseChannel::kTurnX},
                 .names = {"shoulder", "elbow"}}
            ),
            "Joint angles"
        );
        renderer.Attach(
            ReadingView<truth::JointVelocity, 2>(
                {sim.Sensor<truth::JointVelocity>("shoulder_rate"),
                 sim.Sensor<truth::JointVelocity>("elbow_rate")},
                {.channels = {MotionChannel::kAngularX},
                 .names = {"shoulder", "elbow"}}
            ),
            "Joint rates"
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
// Example: two_joint_arm scene.arow sim_config.yaml --headless
int main(int argc, char** argv) {
  Args args;
  if (!ParseArgs(argc, argv, args)) {
    std::cerr << "usage: two_joint_arm <two_joint_arm.arow> <sim_config.yaml> "
                 "[--headless] [--seconds N] [--integrator NAME]\n";
    return 1;
  }
  try {
    return Run(args);
  } catch (const std::exception& e) {
    std::cerr << "two_joint_arm: " << e.what() << '\n';
    return 1;
  }
}
