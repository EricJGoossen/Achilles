// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks what examples/viewer/ assumes of the scenes it runs: every example
// folder with no program of its own loads, with or without its config, and
// steps on the viewer's default integrator and dt without blowing up.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "domain/attachment/sim_quantities.hpp"
#include "interface/simulation.hpp"

using achilles::interface::Simulation;
namespace quantity = achilles::domain::attachment::quantity;

namespace {

constexpr float kDt = 0.002F;  // the viewer's default, s

// Every example folder holding a scene but no program: the viewer's.
std::vector<std::filesystem::path> ViewerScenes() {
  std::vector<std::filesystem::path> scenes;
  const std::filesystem::path root =
      std::filesystem::path(ACHILLES_SOURCE_DIR) / "examples";
  for (const auto& entry : std::filesystem::directory_iterator(root)) {
    const std::string name = entry.path().filename().string();
    const auto arow = entry.path() / (name + ".arow");
    if (std::filesystem::exists(arow) &&
        !std::filesystem::exists(entry.path() / (name + ".cpp"))) {
      scenes.push_back(arow);
    }
  }
  return scenes;
}

// Steps `sim` for half a second; false if any joint's pose isn't finite.
bool StaysFinite(Simulation& sim) {
  for (int i = 0; i < 250; ++i) {
    sim.Step(kDt);
  }
  return std::ranges::all_of(sim.Joints(), [&](const auto& joint) {
    const auto pose = sim.State<const quantity::JointPosition>(joint).Read();
    return std::isfinite(pose.Translation().Norm()) &&
           std::isfinite(pose.Rotation().W());
  });
}

}  // namespace

// There are such scenes, or this test checks nothing.
TEST(ViewerScenes, ThereAreScenesWithoutAProgram) {
  EXPECT_FALSE(ViewerScenes().empty());
}

// Each runs on the viewer's defaults: semi-implicit Euler at 2 ms, with its
// own config.
TEST(ViewerScenes, EachRunsWithItsConfig) {
  for (const auto& arow : ViewerScenes()) {
    Simulation sim;
    sim.LoadArowFile(arow.string());
    const auto config = arow.parent_path() / "sim_config.yaml";
    if (std::filesystem::exists(config)) {
      sim.LoadConfigFile(config.string());
    }
    sim.Init(1);
    EXPECT_TRUE(StaysFinite(sim)) << arow;
  }
}

// The config is optional to the viewer: without one, defaults stand.
TEST(ViewerScenes, EachRunsWithoutAConfig) {
  for (const auto& arow : ViewerScenes()) {
    Simulation sim;
    sim.LoadArowFile(arow.string());
    sim.Init(1);
    EXPECT_TRUE(StaysFinite(sim)) << arow;
  }
}
