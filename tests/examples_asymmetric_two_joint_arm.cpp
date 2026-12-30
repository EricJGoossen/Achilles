// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks examples/asymmetric_two_joint_arm/ -- a scene the viewer runs, there
// to benchmark integrators on velocity-dependent self-coupling -- behaves as
// that use assumes: its elbow turns about its own z, not x, and starts
// moving, so it keeps turning though gravity has no direct torque about it.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "domain/attachment/sim_quantities.hpp"
#include "interface/simulation.hpp"

using achilles::interface::Simulation;
namespace quantity = achilles::domain::attachment::quantity;

namespace {

constexpr float kDt = 0.002F;  // the viewer's default, s

std::string Dir() {
  return std::string(ACHILLES_SOURCE_DIR) +
         "/examples/asymmetric_two_joint_arm/";
}

}  // namespace

// Over a second the shoulder swings about x and the elbow turns about z, and
// only about z: the asymmetry the scene exists for.
TEST(AsymmetricTwoJointArm, TheElbowTurnsAboutItsOwnZ) {
  Simulation sim;
  sim.LoadArowFile(Dir() + "asymmetric_two_joint_arm.arow");
  sim.LoadConfigFile(Dir() + "sim_config.yaml");
  sim.Init(1);
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  const auto elbow =
      sim.State<const quantity::JointPosition>({"arm_asym", "elbow"});
  const auto shoulder =
      sim.State<const quantity::JointPosition>({"arm_asym", "shoulder"});
  const auto elbow_start = elbow.Read().Rotation();
  const auto shoulder_start = shoulder.Read().Rotation();
  for (int i = 0; i < 500; ++i) {
    sim.Step(kDt);
  }
  const auto e = elbow.Read().Rotation();
  EXPECT_GT(
      std::abs(
          2.0F * std::atan2(e.Z(), e.W()) -
          2.0F * std::atan2(elbow_start.Z(), elbow_start.W())
      ),
      0.01F
  );
  EXPECT_NEAR(e.X(), 0.0F, 1e-5F);
  EXPECT_NEAR(e.Y(), 0.0F, 1e-5F);
  const auto s = shoulder.Read().Rotation();
  EXPECT_GT(std::abs(s.X() - shoulder_start.X()), 0.005F);
}
