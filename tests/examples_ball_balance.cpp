// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Validates examples/ball_balance/ -- the scene scripts/run-ball-balance.sh
// drives -- end to end: actuators on two pivots of each of several copies
// of one archetype, a free ball rolling on a moving plate, and contact
// between them. Each piece has its own tests; this is the one place that
// checks they compose into plates that tip the way ball_balance.cpp
// assumes, that can catch and center a dropped ball, and that answer only
// to their own actuators.
//
// Reads the real files, so an edit to the scene that breaks it fails here
// -- but with plate_rig.arow's and ball.arow's one copy each raised to 2,
// so one plate can be checked against another.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "achilles/build_config.hpp"
#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/spatial/transform.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "support/joint_row.hpp"
#include "support/temp_dir.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::aba::ABAField;
using achilles::domain::sensing::Camera;
using achilles::domain::sensing::Encoder;
using achilles::interface::AngularActuator;
using achilles::interface::JointAddress;
using achilles::interface::Simulation;
using achilles::policy::ordering::TopologicalOrdering;
using achilles::test_support::JointRow;
using achilles::test_support::TempDir;

namespace {

constexpr ScalarOperationT kDt = 0.004F;  // ball_balance.cpp's
constexpr std::size_t kPlateCount = 2;    // copies, raised from 1
constexpr float kPlateSpacing = 0.6F;
constexpr float kPlateTop = 0.52F;  // the pivot 0.5 up, plus the plate
constexpr float kBallRadius = 0.08F;

std::filesystem::path ExampleDir() {
  return std::filesystem::path(__FILE__).parent_path().parent_path() /
         "examples" / "ball_balance";
}

std::filesystem::path SharedDir() {
  return ExampleDir().parent_path() / "shared";
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// `file`'s text with its "copies: 1" raised to "copies: 2". Fails the
// calling test if the scene no longer says 1.
std::string RaiseCopies(const std::string& file) {
  std::string text = ReadFile(SharedDir() / "robots" / file);
  const std::string copies = "copies: 1";
  std::size_t at = text.find(copies);
  EXPECT_NE(at, std::string::npos) << file << "'s copies changed";
  if (at != std::string::npos) {
    text.replace(at, copies.size(), "copies: 2");
  }
  return text;
}

// Moves a root joint to (x, y, z),
// keeping its rotation, and stops it.
void Place(const Simulation& sim, std::size_t row, float x, float y, float z) {
  auto view = sim.Context().ViewFor<ABAAlgorithm>();
  auto pose = view.Load<ABAField::kJointPosition, ScalarOperationT>(row);
  const auto& q = pose.Rotation();
  view.Store<ABAField::kJointPosition, ScalarOperationT>(
      row, decltype(pose)(x, y, z, q.W(), q.X(), q.Y(), q.Z())
  );
  view.Store<ABAField::kJointVelocity, ScalarOperationT>(row, {});
}

// Turns a pivot back to level and stops it: the scene starts tipped, for
// the demo.
void Level(const Simulation& sim, std::size_t row) {
  auto view = sim.Context().ViewFor<ABAAlgorithm>();
  view.Store<ABAField::kJointPosition, ScalarOperationT>(
      row, achilles::domain::spatial::Transform<ScalarOperationT>::Identity()
  );
  view.Store<ABAField::kJointVelocity, ScalarOperationT>(row, {});
}

// One copy's rows and pivot motors.
struct Rig {
  std::size_t post;
  std::size_t gimbal;
  std::size_t plate;
  std::size_t ball;
  AngularActuator tilt_x;
  AngularActuator tilt_z;
};

Rig AttachRig(const Simulation& sim, std::size_t instance) {
  return {
      JointRow(sim, {"plate_rig", "post", instance}),
      JointRow(sim, {"plate_rig", "gimbal", instance}),
      JointRow(sim, {"plate_rig", "plate", instance}),
      JointRow(sim, {"ball", "ball", instance}),
      sim.Actuator<achilles::interface::truth::Torque>(
          "gimbal_motor", instance
      ),
      sim.Actuator<achilles::interface::truth::Torque>("plate_motor", instance),
  };
}

// The ball's center relative to its plate's pivot, in the scene's axes -- the
// same reading ball_balance.cpp's TrueBallOnPlate makes.
std::array<float, 3> BallOnPlate(const Simulation& sim, const Rig& rig) {
  auto view = sim.Context().ViewFor<ABAAlgorithm>();
  auto ball = view.Load<ABAField::kWorldTransform, ScalarOperationT>(rig.ball);
  auto pivot = view.Load<ABAField::kWorldTransform, ScalarOperationT>(rig.plate)
                   .Translation();
  const auto& q = ball.Rotation();
  float up_x = 2.0F * ((q.X() * q.Y()) - (q.W() * q.Z()));
  float up_y = 1.0F - (2.0F * ((q.X() * q.X()) + (q.Z() * q.Z())));
  float up_z = 2.0F * ((q.Y() * q.Z()) + (q.W() * q.X()));
  // Then from world axes back to the scene's own (ball_balance.arow's
  // world joint turned its +y to the world's +z): world (x, y, z) is
  // scene (x, z, -y).
  float x = ball.Translation().X() + (kBallRadius * up_x) - pivot.X();
  float y = ball.Translation().Y() + (kBallRadius * up_y) - pivot.Y();
  float z = ball.Translation().Z() + (kBallRadius * up_z) - pivot.Z();
  return {x, z, -y};
}

// ball_balance.cpp's inner loop, on the pivot's exact angle rather than its
// encoder's: drives one pivot to `target` radians. `use_z` picks the angle
// about Z (the plate's pivot) rather than X (the gimbal's); either way the
// rate is the joint's one generalized velocity.
void HoldPivot(
    const Simulation& sim,
    const AngularActuator& motor,
    std::size_t row,
    float target,
    bool use_z
) {
  auto view = sim.Context().ViewFor<ABAAlgorithm>();
  const auto& q =
      view.Load<ABAField::kJointPosition, ScalarOperationT>(row).Rotation();
  float angle = 2.0F * std::atan2(use_z ? q.Z() : q.X(), q.W());
  float rate =
      view.Load<ABAField::kJointVelocity, ScalarOperationT>(row).Angular().X();
  float torque = (25.0F * (target - angle)) - (1.5F * rate);
  motor.Apply(std::clamp(torque, -8.0F, 8.0F));
}

class BallBalanceScene : public ::testing::Test {
 protected:
  void SetUp() override {
    // ball_balance.arow carries a camera, which renders only on the GPU.
    if constexpr (!achilles::kWithGpu) {
      GTEST_SKIP() << "the scene's camera renders only on the GPU";
    }
    // The real scene, copied whole, with only the copies raised.
    std::filesystem::copy(
        SharedDir(),
        dir_.Path() / "shared",
        std::filesystem::copy_options::recursive
    );
    dir_.Write("shared/robots/plate_rig.arow", RaiseCopies("plate_rig.arow"));
    dir_.Write("shared/robots/ball.arow", RaiseCopies("ball.arow"));
    std::filesystem::create_directory(dir_.Path() / "scene");
    dir_.Write(
        "scene/plate_camera.arow", ReadFile(ExampleDir() / "plate_camera.arow")
    );
    std::filesystem::path arow = dir_.Write(
        "scene/ball_balance.arow", ReadFile(ExampleDir() / "ball_balance.arow")
    );

    sim_.LoadArowFile(arow.string());
    sim_.LoadConfigFile((ExampleDir() / "sim_config.yaml").string());
    sim_.Init();
    // The integrator ball_balance.cpp runs with.
    sim_.SetIntegrator(Simulation::Integrator::kSemiImplicitEuler);
    for (std::size_t i = 0; i < kPlateCount; ++i) {
      rigs_.push_back(AttachRig(sim_, i));
      Place(sim_, rigs_.back().post, PlateX(i), 0.0F, 0.0F);
      Level(sim_, rigs_.back().gimbal);
      Level(sim_, rigs_.back().plate);
    }
  }

  static float PlateX(std::size_t index) {
    return static_cast<float>(index) * kPlateSpacing;
  }

  // Sets ball `index` down at (x, z) from its plate's center, `height`
  // above the plate's top face.
  void SetBall(std::size_t index, float x, float z, float height) {
    Place(sim_, rigs_[index].ball, PlateX(index) + x, kPlateTop + height, z);
  }

  // Steps for `seconds`, calling `control` before every Step. Returns false
  // if any Step fails.
  template <typename ControlT>
  bool Run(float seconds, ControlT control) {
    for (float t = 0.0F; t < seconds; t += kDt) {
      control();
      sim_.Step(kDt);
    }
    return true;
  }

  TempDir dir_;
  Simulation sim_;
  std::vector<Rig> rigs_;
};

// The real scene, unchanged: one plate, one ball, the plate camera and the
// pivot encoders, as ball_balance.cpp reads them.
class BallBalanceSensors : public ::testing::Test {
 protected:
  void SetUp() override {
    if constexpr (!achilles::kWithGpu) {
      GTEST_SKIP() << "the scene's camera renders only on the GPU";
    }
    sim_.LoadArowFile((ExampleDir() / "ball_balance.arow").string());
    sim_.LoadConfigFile((ExampleDir() / "sim_config.yaml").string());
    sim_.Init();
    sim_.SetIntegrator(Simulation::Integrator::kSemiImplicitEuler);
    rig_ = std::make_unique<Rig>(AttachRig(sim_, 0));
  }

  // Turns a pivot to `angle` about its axis and stops it.
  void Turn(std::size_t row, float angle, bool about_z) {
    auto view = sim_.Context().ViewFor<ABAAlgorithm>();
    const float c = std::cos(0.5F * angle);
    const float s = std::sin(0.5F * angle);
    view.Store<ABAField::kJointPosition, ScalarOperationT>(
        row,
        achilles::domain::spatial::Transform<ScalarOperationT>(
            0.0F, 0.0F, 0.0F, c, about_z ? 0.0F : s, 0.0F, about_z ? s : 0.0F
        )
    );
    view.Store<ABAField::kJointVelocity, ScalarOperationT>(row, {});
  }

  Simulation sim_;
  std::unique_ptr<Rig> rig_;
};

}  // namespace

// ball_balance.cpp's kPivot: the plate's pivot sits 0.5 m above the world
// origin, whatever the plate's tilt. A move in plate_rig.arow that broke it
// would offset every sighting the tracker makes.
TEST_F(BallBalanceSensors, PivotSitsWhereTheControllerAssumes) {
  Turn(rig_->gimbal, 0.1F, false);
  Turn(rig_->plate, -0.1F, true);
  sim_.Step(kDt);
  auto pivot =
      sim_.Context()
          .ViewFor<ABAAlgorithm>()
          .Load<ABAField::kWorldTransform, ScalarOperationT>(rig_->plate)
          .Translation();
  EXPECT_NEAR(pivot.X(), 0.0F, 1e-4F);
  EXPECT_NEAR(pivot.Y(), 0.0F, 1e-4F);
  EXPECT_NEAR(pivot.Z(), 0.5F, 1e-4F);
}

// Each pivot's encoder reads its own pivot's angle, with the sign the inner
// loop drives toward: positive about +X for the gimbal, +Z for the plate.
TEST_F(BallBalanceSensors, EachEncoderReadsItsOwnPivotsAngle) {
  Turn(rig_->gimbal, 0.1F, false);
  Turn(rig_->plate, -0.05F, true);
  sim_.Step(kDt);
  EXPECT_NEAR(
      sim_.Sensor<Encoder>("gimbal_encoder").Read().value.position, 0.1F, 0.005F
  );
  EXPECT_NEAR(
      sim_.Sensor<Encoder>("plate_encoder").Read().value.position,
      -0.05F,
      0.005F
  );
}

// The plate camera sees the ball as its orange pixels, and casting their
// centroid back through the pinhole at their mean depth lands within a
// couple of centimeters of the ball's true center: what BallTracker relies
// on. Plate and ground pixels must not pass for the ball's.
TEST_F(BallBalanceSensors, CameraSeesTheBallWhereItIs) {
  Level(sim_, rig_->gimbal);
  Level(sim_, rig_->plate);
  Place(sim_, rig_->ball, 0.05F, kPlateTop, -0.04F);
  // A few frames at 30 a second, pipelined: the latest one sees the ball
  // where it was set down, rolling hardly at all on the level plate.
  for (int i = 0; i < 40; ++i) {
    sim_.Step(kDt);
  }
  const auto camera = sim_.Sensor<Camera>("plate_camera");
  const auto frame = camera.Read().value;
  ASSERT_GT(frame.width, 0U);
  const auto& image = camera.State().images[frame.image];
  double sum_u = 0.0;
  double sum_v = 0.0;
  double sum_depth = 0.0;
  std::size_t count = 0;
  for (std::uint32_t row = 0; row < frame.height; ++row) {
    for (std::uint32_t col = 0; col < frame.width; ++col) {
      const std::size_t pixel = (std::size_t{row} * frame.width) + col;
      const int red = image.rgb[3 * pixel];
      const int blue = image.rgb[(3 * pixel) + 2];
      if (red - blue > 60 && std::isfinite(image.depth[pixel])) {
        sum_u += (col + 0.5) / frame.width;
        sum_v += (row + 0.5) / frame.height;
        sum_depth += image.depth[pixel];
        ++count;
      }
    }
  }
  // The ball, 16 cm across about 1.2 m away, is a few thousand pixels; the
  // whole plate would be far more.
  ASSERT_GT(count, 200U);
  EXPECT_LT(count, 20000U);
  const auto n = static_cast<double>(count);
  const auto u = static_cast<float>(sum_u / n);
  const auto v = static_cast<float>(sum_v / n);
  const auto depth = static_cast<float>(sum_depth / n);
  const float fov = camera.Config().GetParams().horizontal_fov;
  const float focal_x = 1.0F / std::tan(0.5F * fov);
  const float focal_y = focal_x * static_cast<float>(frame.width) /
                        static_cast<float>(frame.height);
  using Vector3 = achilles::domain::math::Vector3<float>;
  const Vector3 ray = frame.world_from_camera.Rotation().Rotate(Vector3(
      depth,
      (1.0F - (2.0F * u)) * depth / focal_x,
      (1.0F - (2.0F * v)) * depth / focal_y
  ));
  const Vector3 seen = frame.world_from_camera.Translation() + ray +
                       (ray.Normalize() * (2.0F / 3.0F * kBallRadius));

  auto ball =
      sim_.Context()
          .ViewFor<ABAAlgorithm>()
          .Load<ABAField::kWorldTransform, ScalarOperationT>(rig_->ball);
  const Vector3 up = ball.Rotation().Rotate(Vector3(0.0F, 1.0F, 0.0F));
  const Vector3 center = ball.Translation() + (up * kBallRadius);
  EXPECT_NEAR(seen.X(), center.X(), 0.02F);
  EXPECT_NEAR(seen.Y(), center.Y(), 0.02F);
  EXPECT_NEAR(seen.Z(), center.Z(), 0.02F);
}

// Holding plate 0 tilted positively about X must roll its ball toward +z,
// and plate 1 tilted positively about Z must roll its ball toward -x --
// the signs ball_balance.cpp's outer loop relies on.
TEST_F(BallBalanceScene, PositiveTiltsRollTheBallTheWayTheControllerAssumes) {
  SetBall(0, 0.0F, 0.0F, 0.0F);
  SetBall(1, 0.0F, 0.0F, 0.0F);
  constexpr float kTilt = 0.1F;
  ASSERT_TRUE(Run(0.35F, [&] {
    HoldPivot(sim_, rigs_[0].tilt_x, rigs_[0].gimbal, kTilt, false);
    HoldPivot(sim_, rigs_[0].tilt_z, rigs_[0].plate, 0.0F, true);
    HoldPivot(sim_, rigs_[1].tilt_x, rigs_[1].gimbal, 0.0F, false);
    HoldPivot(sim_, rigs_[1].tilt_z, rigs_[1].plate, kTilt, true);
  }));

  auto ball0 = BallOnPlate(sim_, rigs_[0]);
  auto ball1 = BallOnPlate(sim_, rigs_[1]);
  EXPECT_GT(ball0[2], 0.01F);
  EXPECT_NEAR(ball0[0], 0.0F, 0.005F);
  EXPECT_LT(ball1[0], -0.01F);
  EXPECT_NEAR(ball1[2], 0.0F, 0.005F);
}

// A ball dropped off center onto plate 1, which runs ball_balance.cpp's two
// loops, ends up near the center within a second; the same drop onto plate 0,
// whose motors never act, ends with the ball off the plate. Checks both that
// the catch comes from the actuators and that each actuator drives its own
// copy.
TEST_F(BallBalanceScene, OnlyTheControlledPlateCatchesItsBall) {
  constexpr float kBallGain = 3.6F;
  constexpr float kBallRateGain = 1.1F;
  constexpr float kMaxTilt = 0.25F;
  SetBall(0, 0.1F, 0.1F, 0.1F);
  SetBall(1, 0.1F, 0.1F, 0.1F);
  std::array<float, 2> last = {0.1F, 0.1F};
  ASSERT_TRUE(Run(1.0F, [&] {
    // ball_balance.cpp's outer loop toward the center, with velocity by a
    // plain finite difference.
    auto ball = BallOnPlate(sim_, rigs_[1]);
    float velocity_x = (ball[0] - last[0]) / kDt;
    float velocity_z = (ball[2] - last[1]) / kDt;
    last = {ball[0], ball[2]};
    float tilt_x = std::clamp(
        -(kBallGain * ball[2]) - (kBallRateGain * velocity_z),
        -kMaxTilt,
        kMaxTilt
    );
    float tilt_z = std::clamp(
        (kBallGain * ball[0]) + (kBallRateGain * velocity_x),
        -kMaxTilt,
        kMaxTilt
    );
    HoldPivot(sim_, rigs_[1].tilt_x, rigs_[1].gimbal, tilt_x, false);
    HoldPivot(sim_, rigs_[1].tilt_z, rigs_[1].plate, tilt_z, true);
  }));

  auto caught = BallOnPlate(sim_, rigs_[1]);
  EXPECT_GT(caught[1], 0.0F);  // still on top of its plate
  EXPECT_LT(std::hypot(caught[0], caught[2]), 0.02F);
  auto dropped = BallOnPlate(sim_, rigs_[0]);
  EXPECT_LT(dropped[1], 0.0F);  // below its plate's pivot: fell off
}
