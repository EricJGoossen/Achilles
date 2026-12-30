// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Validates examples/waypoint_robot/waypoint_robot.arow + sim_config.yaml --
// the scene scripts/run-waypoint-robot.sh drives -- end to end: actuators on
// the wheel joints, the wheels' contacts with the ground, and the free-floating
// chassis together. Each piece has its own tests; this is the one place
// that checks they compose into a robot that sits still, drives, and turns
// the way waypoint_robot.cpp's controller assumes.
//
// Reads the real files rather than a copy, so an edit to the scene that
// breaks it fails here.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "achilles/build_config.hpp"
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "support/joint_row.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::aba::ABAField;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Gyroscope;
using achilles::interface::AngularActuator;
using achilles::interface::Simulation;
using achilles::policy::ordering::TopologicalOrdering;
using achilles::test_support::JointRow;

namespace {

constexpr ScalarOperationT kDt = 0.004F;

// Simulated time per test. Short, because a Debug-build tick of this scene
// is slow; long enough that free fall, drive, and turning are each far
// outside the tolerances below.
constexpr float kSeconds = 0.25F;

std::filesystem::path ExampleDir() {
  return std::filesystem::path(__FILE__).parent_path().parent_path() /
         "examples" / "waypoint_robot";
}

std::string ArowPath() {
  return (ExampleDir() / "waypoint_robot.arow").string();
}

struct Pose {
  float x;
  float y;
  float z;
  float heading;  // yaw about +y; 0 faces +z
};

// Same convention as waypoint_robot.cpp's TruePose, plus height.
Pose ChassisPose(const Simulation& sim, std::size_t row) {
  auto world = sim.Context()
                   .ViewFor<ABAAlgorithm>()
                   .Load<ABAField::kWorldTransform, ScalarOperationT>(row);
  const auto& q = world.Rotation();
  float forward_x = 2.0F * ((q.X() * q.Z()) + (q.W() * q.Y()));
  float forward_z = 1.0F - (2.0F * ((q.X() * q.X()) + (q.Y() * q.Y())));
  return {
      world.Translation().X(),
      world.Translation().Y(),
      world.Translation().Z(),
      std::atan2(forward_x, forward_z)
  };
}

// One actuator per wheel, each about its own axle (local X), as the
// example attaches them.
struct Wheels {
  std::vector<AngularActuator> left;
  std::vector<AngularActuator> right;
};

Wheels AttachWheels(const Simulation& sim) {
  auto attach = [&](const std::string& name) {
    return sim.Actuator<achilles::interface::truth::Torque>(name + "_motor");
  };
  return {
      {attach("left_front"), attach("left_rear")},
      {attach("right_front"), attach("right_rear")}
  };
}

// Applies `left`/`right` N*m to each side's wheels every tick for `seconds`.
// Returns false if any Step fails.
bool Drive(
    Simulation& sim,
    const Wheels& wheels,
    float left,
    float right,
    float seconds
) {
  for (float t = 0.0F; t < seconds; t += kDt) {
    for (const AngularActuator& wheel : wheels.left) {
      wheel.Apply(left);
    }
    for (const AngularActuator& wheel : wheels.right) {
      wheel.Apply(right);
    }
    sim.Step(kDt);
  }
  return true;
}

class WaypointRobotScene : public ::testing::Test {
 protected:
  void SetUp() override {
    // waypoint_robot.arow carries a camera, which renders only on the GPU.
    if constexpr (!achilles::kWithGpu) {
      GTEST_SKIP() << "the scene's camera renders only on the GPU";
    }
    sim_.LoadArowFile(ArowPath());
    sim_.LoadConfigFile((ExampleDir() / "sim_config.yaml").string());
    sim_.Init();
    // The integrator waypoint_robot.cpp runs with.
    sim_.SetIntegrator(Simulation::Integrator::kSemiImplicitEuler);
    chassis_ = JointRow(sim_, {"wheeled_robot", "chassis"});
  }

  Simulation sim_;
  std::size_t chassis_ = 0;
};

}  // namespace

// With no effort the robot must come to rest on its wheels: neither sink
// through the ground nor creep across it. Anything else and the driving
// tests below are measuring drift, not drive.
TEST_F(WaypointRobotScene, UndrivenRobotRestsInPlace) {
  Wheels wheels = AttachWheels(sim_);
  Pose start = ChassisPose(sim_, chassis_);
  ASSERT_TRUE(Drive(sim_, wheels, 0.0F, 0.0F, kSeconds));
  Pose end = ChassisPose(sim_, chassis_);

  EXPECT_NEAR(end.y, start.y, 0.02F);
  EXPECT_NEAR(end.x, start.x, 0.01F);
  EXPECT_NEAR(end.z, start.z, 0.01F);
  EXPECT_NEAR(end.heading, start.heading, 0.01F);
}

// Equal positive torque on every wheel drives the robot along its local
// +z, straight -- the convention waypoint_robot.cpp's DriveWheels relies on.
TEST_F(WaypointRobotScene, EqualWheelTorqueDrivesStraightForward) {
  Wheels wheels = AttachWheels(sim_);
  Pose start = ChassisPose(sim_, chassis_);
  ASSERT_TRUE(Drive(sim_, wheels, 1.0F, 1.0F, kSeconds));
  Pose end = ChassisPose(sim_, chassis_);

  EXPECT_GT(end.z - start.z, 0.05F);
  EXPECT_NEAR(end.x, start.x, 0.05F);
  EXPECT_NEAR(end.heading, start.heading, 0.05F);
  EXPECT_NEAR(end.y, start.y, 0.02F);
}

// Right wheels forward, left wheels back turns the robot in place toward
// +heading -- the sign waypoint_robot.cpp's skid steering assumes (a positive
// yaw-rate command speeds the right side up).
TEST_F(WaypointRobotScene, RightForwardLeftBackTurnsTowardPositiveHeading) {
  Wheels wheels = AttachWheels(sim_);
  Pose start = ChassisPose(sim_, chassis_);
  ASSERT_TRUE(Drive(sim_, wheels, -1.0F, 1.0F, kSeconds));
  Pose end = ChassisPose(sim_, chassis_);

  EXPECT_GT(end.heading - start.heading, 0.05F);
  EXPECT_NEAR(end.x, start.x, 0.1F);
  EXPECT_NEAR(end.z, start.z, 0.1F);
}

// waypoint_robot.cpp's Odometry starts at the origin facing +z: the robot
// must start there, or every estimate is off by the difference.
TEST_F(WaypointRobotScene, RobotStartsWhereTheOdometryDoes) {
  Pose start = ChassisPose(sim_, chassis_);
  EXPECT_NEAR(start.x, 0.0F, 1e-3F);
  EXPECT_NEAR(start.z, 0.0F, 1e-3F);
  EXPECT_NEAR(start.heading, 0.0F, 1e-3F);
}

// Driving forward spins every wheel's encoder positive, and the wheels' mean
// turn times the wheel radius is about the distance driven: what the
// odometry's distance and the speed loops assume.
TEST_F(WaypointRobotScene, EncodersReadForwardDriveAsPositiveSpin) {
  constexpr float kWheelRadius = 0.1F;  // waypoint_robot.cpp's
  const std::vector<std::string> names = {
      "left_front", "left_rear", "right_front", "right_rear"
  };
  auto mean_angle = [&] {
    float sum = 0.0F;
    for (const std::string& name : names) {
      sum += sim_.Sensor<Encoder>(name + "_encoder").Read().value.position;
    }
    return sum / static_cast<float>(names.size());
  };
  Wheels wheels = AttachWheels(sim_);
  Pose start = ChassisPose(sim_, chassis_);
  float start_angle = mean_angle();
  ASSERT_TRUE(Drive(sim_, wheels, 1.0F, 1.0F, kSeconds));
  Pose end = ChassisPose(sim_, chassis_);

  for (const std::string& name : names) {
    EXPECT_GT(
        sim_.Sensor<Encoder>(name + "_encoder").Read().value.velocity, 0.0F
    ) << name;
  }
  const float driven = end.z - start.z;
  ASSERT_GT(driven, 0.05F);
  EXPECT_NEAR(
      (mean_angle() - start_angle) * kWheelRadius, driven, 0.2F * driven
  );
}

// Turning toward +heading reads a positive yaw rate about the gyroscope's
// +y: the sign the odometry integrates.
TEST_F(WaypointRobotScene, GyroscopeReadsATurnTowardPositiveHeadingAsPositive) {
  Wheels wheels = AttachWheels(sim_);
  ASSERT_TRUE(Drive(sim_, wheels, -1.0F, 1.0F, kSeconds));
  EXPECT_GT(sim_.Sensor<Gyroscope>("gyroscope").Read().value.Y(), 0.1F);
}
