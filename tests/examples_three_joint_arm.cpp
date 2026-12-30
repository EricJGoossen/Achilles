// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks examples/three_joint_arm/ -- a scene the viewer runs, there to
// benchmark integrators on a chain with more cross-joint coupling than the
// two-joint arm -- behaves as that use assumes: let go under gravity, every
// joint swings.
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
  return std::string(ACHILLES_SOURCE_DIR) + "/examples/three_joint_arm/";
}

// A joint's turn about its own x, from its position.
float Angle(const Simulation& sim, const std::string& joint) {
  const auto q = sim.State<const quantity::JointPosition>({"arm3", joint})
                     .Read()
                     .Rotation();
  return 2.0F * std::atan2(q.X(), q.W());
}

}  // namespace

// Over a second every one of the three joints moves: the chain couples
// all of them, which is what it's there to benchmark.
TEST(ThreeJointArm, EveryJointSwings) {
  Simulation sim;
  sim.LoadArowFile(Dir() + "three_joint_arm.arow");
  sim.LoadConfigFile(Dir() + "sim_config.yaml");
  sim.Init(1);
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  const float shoulder = Angle(sim, "shoulder");
  const float elbow = Angle(sim, "elbow");
  const float wrist = Angle(sim, "wrist");
  for (int i = 0; i < 500; ++i) {
    sim.Step(kDt);
  }
  EXPECT_GT(std::abs(Angle(sim, "shoulder") - shoulder), 0.01F);
  EXPECT_GT(std::abs(Angle(sim, "elbow") - elbow), 0.01F);
  EXPECT_GT(std::abs(Angle(sim, "wrist") - wrist), 0.01F);
  EXPECT_TRUE(std::isfinite(Angle(sim, "wrist")));
}
