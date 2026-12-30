// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Reading and writing the running sim's own state from outside it
// (interface::StateHandle, Simulation::State): every listed quantity read,
// only those listed ReadWrite written.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "domain/attachment/sim_quantities.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/transform.hpp"
#include "interface/simulation.hpp"
#include "interface/state_handle.hpp"
#include "interface/state_quantities.hpp"
#include "interface/writable_handle.hpp"
#include "support/sensing_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::layout::JointAddress;
using achilles::domain::math::Vector3;
using achilles::interface::Simulation;
using achilles::interface::StateHandle;
using achilles::interface::WritableHandleLike;
using achilles::test_support::Archetype;
using achilles::test_support::kZUpConfig;
using achilles::test_support::SceneJoint;
using achilles::test_support::TempDir;
namespace quantity = achilles::interface::quantity;

// What's meant to be written, and what only to be read.
static_assert(achilles::interface::kWritableV<quantity::JointPosition>);
static_assert(achilles::interface::kWritableV<quantity::JointVelocity>);
static_assert(achilles::interface::kWritableV<quantity::VisualColor>);
static_assert(achilles::interface::kReadableV<quantity::WorldTransform>);
static_assert(!achilles::interface::kWritableV<quantity::WorldTransform>);

// A const handle only reads; a writable one makes one, explicitly, never
// back.
static_assert(WritableHandleLike<StateHandle<quantity::JointPosition>>);
static_assert(!WritableHandleLike<StateHandle<const quantity::JointPosition>>);
static_assert(std::is_constructible_v<
              StateHandle<const quantity::JointPosition>,
              StateHandle<quantity::JointPosition>>);
static_assert(!std::is_convertible_v<
              StateHandle<quantity::JointPosition>,
              StateHandle<const quantity::JointPosition>>);
static_assert(!std::is_constructible_v<
              StateHandle<quantity::JointPosition>,
              StateHandle<const quantity::JointPosition>>);

namespace {

constexpr float kDt = 0.002F;

// A welded world with two copies of a one-joint arm, each spinning about
// its roll joint at 1 rad/s.
class Arms : public ::testing::Test {
 protected:
  void SetUp() override {
    SceneJoint world{.name = "world"};
    dir_.Write("world.arow", Archetype("world", {world}, {"arm.arow"}));
    dir_.Write(
        "arm.arow",
        "copies: 2\n" +
            Archetype(
                "arm",
                {SceneJoint{
                    .name = "link", .dof = 0, .velocity = {1.0F, 0, 0, 0, 0, 0}
                }},
                {},
                "world",
                "world"
            )
    );
    dir_.Write("config.yaml", kZUpConfig);
    sim_.LoadArowFile((dir_.Path() / "world.arow").string());
    sim_.LoadConfigFile((dir_.Path() / "config.yaml").string());
    sim_.Init(1);
  }

  void Steps(int count) {
    for (int i = 0; i < count; ++i) {
      sim_.Step(kDt);
    }
  }

  // How far copy `copy`'s link has rolled.
  float Roll(std::size_t copy) const {
    return sim_.State<const quantity::JointPosition>(Link(copy))
        .Read()
        .Rotation()
        .AngleAbout(Vector3<float>::UnitX());
  }

  static JointAddress Link(std::size_t copy) {
    return {.archetype = "arm", .joint = "link", .instance = copy};
  }

  TempDir dir_;
  Simulation sim_;
};

}  // namespace

// A handle reads its own copy's row, kept current by Step.
TEST_F(Arms, ReadsEachJointWhereTheSimHasMovedIt) {
  Steps(10);
  for (std::size_t copy = 0; copy < 2; ++copy) {
    EXPECT_NEAR(Roll(copy), 10 * kDt, 1e-4F) << "copy " << copy;
  }
}

// A write is state: the sim carries on from it, on that copy only.
TEST_F(Arms, AWrittenVelocityStaysUntilTheSimMovesItOn) {
  Steps(5);
  // Stop copy 1; copy 0 keeps spinning.
  sim_.State<quantity::JointVelocity>(Link(1)).Write({});
  const float stopped_at = Roll(1);
  Steps(20);
  EXPECT_NEAR(Roll(1), stopped_at, 1e-6F);
  EXPECT_NEAR(Roll(0), 25 * kDt, 1e-4F);
}

// A written pose is where the next Step starts from.
TEST_F(Arms, AWrittenPositionIsWhereTheSimGoesOnFrom) {
  const auto link = sim_.State<quantity::JointPosition>(Link(0));
  auto pose = link.Read();
  pose = achilles::domain::spatial::Transform<float>(
      0, 0, 0, std::cos(0.25F), std::sin(0.25F), 0, 0  // 0.5 rad about x
  );
  link.Write(pose);
  // Read straight back, before any step.
  EXPECT_NEAR(Roll(0), 0.5F, 1e-5F);
  Steps(10);
  EXPECT_NEAR(Roll(0), 0.5F + (10 * kDt), 1e-4F);
  // And the body's world pose, worked out from it, follows on the step --
  // from where the step began, so one tick behind the joint it moved on.
  const float world_roll = sim_.State<const quantity::WorldTransform>(Link(0))
                               .Read()
                               .Rotation()
                               .AngleAbout(Vector3<float>::UnitX());
  EXPECT_NEAR(world_roll, Roll(0) - kDt, 1e-4F);
}

// A const handle views the same value, not a copy.
TEST_F(Arms, AReadOnlyHandleSeesWhatTheWritableOneWrites) {
  const StateHandle<quantity::VisualColor> color =
      sim_.State<quantity::VisualColor>(Link(1));
  const StateHandle<const quantity::VisualColor> looking(color);
  color.Write(Vector3<float>(0.25F, 0.5F, 0.75F));
  EXPECT_FLOAT_EQ(looking.Read().Y(), 0.5F);
}

// A wrong joint or instance throws by name, not a handle to garbage.
TEST_F(Arms, SaysWhatWasWrong) {
  EXPECT_THROW(
      (void)sim_.State<const quantity::JointPosition>(
          {.archetype = "arm", .joint = "nope"}
      ),
      std::invalid_argument
  );
  EXPECT_THROW(
      (void)sim_.State<const quantity::JointPosition>(
          {.archetype = "arm", .joint = "link", .instance = 2}
      ),
      std::invalid_argument
  );
}

// Joints() lists every address State() takes, copy by copy.
TEST_F(Arms, JointsListsEveryJointsAddress) {
  std::vector<std::string> listed;
  for (const JointAddress& joint : sim_.Joints()) {
    listed.push_back(
        joint.archetype + "." + joint.joint + " #" +
        std::to_string(joint.instance)
    );
  }
  EXPECT_EQ(
      listed,
      (std::vector<std::string>{"world.world #0", "arm.link #0", "arm.link #1"})
  );
}

// No handle exists before the sim does.
TEST(StateHandleBeforeInit, Throws) {
  Simulation sim;
  EXPECT_THROW(
      (void)sim.State<const quantity::JointPosition>(
          {.archetype = "arm", .joint = "link"}
      ),
      std::runtime_error
  );
}

// Every quantity on the list is readable; exactly the ones the sim keeps
// from tick to tick are writable.
static_assert(achilles::interface::kReadableV<quantity::JointAcceleration>);
static_assert(achilles::interface::kReadableV<quantity::JointSubspace>);
static_assert(achilles::interface::kReadableV<quantity::SpatialVelocity>);
static_assert(achilles::interface::kReadableV<quantity::SpatialAcceleration>);
static_assert(achilles::interface::kReadableV<quantity::CollisionPose>);
static_assert(achilles::interface::kReadableV<quantity::CollisionExtents>);
static_assert(achilles::interface::kReadableV<quantity::CollisionRadius>);
static_assert(achilles::interface::kWritableV<quantity::VisualPose>);
static_assert(achilles::interface::kWritableV<quantity::VisualExtents>);
static_assert(achilles::interface::kWritableV<quantity::VisualShape>);
static_assert(!achilles::interface::kWritableV<quantity::JointAcceleration>);
static_assert(!achilles::interface::kWritableV<quantity::JointSubspace>);
static_assert(!achilles::interface::kWritableV<quantity::SpatialVelocity>);
static_assert(!achilles::interface::kWritableV<quantity::SpatialAcceleration>);
static_assert(!achilles::interface::kWritableV<quantity::CollisionPose>);
static_assert(!achilles::interface::kWritableV<quantity::CollisionExtents>);
static_assert(!achilles::interface::kWritableV<quantity::CollisionRadius>);

namespace {

// Something not on the list at all: neither read nor written.
struct NotAQuantity {
  using Value = float;
};
static_assert(!achilles::interface::kReadableV<NotAQuantity>);
static_assert(!achilles::interface::kWritableV<NotAQuantity>);

// One welded body with a collision box and ball of its own, to read back.
class Shapes : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_.Write(
        "shape.arow",
        Archetype(
            "shape",
            {SceneJoint{
                .name = "body",
                .dof = 0,
                .extents = {0.1F, 0.2F, 0.3F},
                .radius = 0.05F,
                .group = 1,
                .mask = 1
            }}
        )
    );
    dir_.Write("config.yaml", kZUpConfig);
    sim_.LoadArowFile((dir_.Path() / "shape.arow").string());
    sim_.LoadConfigFile((dir_.Path() / "config.yaml").string());
    sim_.Init(1);
  }

  static JointAddress Body() { return {.archetype = "shape", .joint = "body"}; }

  TempDir dir_;
  Simulation sim_;
};

}  // namespace

// Every listed quantity reads back what the scene gave it, or what the sim
// worked out from that.
TEST_F(Shapes, EveryListedQuantityReads) {
  sim_.Step(kDt);
  const auto extents =
      sim_.State<const quantity::CollisionExtents>(Body()).Read();
  EXPECT_FLOAT_EQ(extents.X(), 0.1F);
  EXPECT_FLOAT_EQ(extents.Y(), 0.2F);
  EXPECT_FLOAT_EQ(extents.Z(), 0.3F);
  EXPECT_FLOAT_EQ(
      sim_.State<const quantity::CollisionRadius>(Body()).Read().Value(), 0.05F
  );

  // Its one freedom: one column of its subspace, with a single 1 in it.
  const auto subspace =
      sim_.State<const quantity::JointSubspace>(Body()).Read();
  int ones = 0;
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t col = 0; col < 6; ++col) {
      ones += subspace(row, col) == 1.0F ? 1 : 0;
    }
  }
  EXPECT_EQ(ones, 1);

  // At rest at the origin, unturned: where it is, how it moves and how its
  // collision shape sits are all the identity, or nothing.
  const auto world = sim_.State<const quantity::WorldTransform>(Body()).Read();
  EXPECT_NEAR(world.Translation().Norm(), 0.0F, 1e-6F);
  EXPECT_NEAR(world.Rotation().W(), 1.0F, 1e-6F);
  const auto pose = sim_.State<const quantity::CollisionPose>(Body()).Read();
  EXPECT_NEAR(pose.Rotation().W(), 1.0F, 1e-6F);
  // Readable whatever their values: the sim's own accelerations and
  // velocities.
  (void)sim_.State<const quantity::JointAcceleration>(Body()).Read();
  (void)sim_.State<const quantity::SpatialVelocity>(Body()).Read();
  (void)sim_.State<const quantity::SpatialAcceleration>(Body()).Read();
}

// Each writable visual quantity reads back exactly what was written.
TEST_F(Shapes, EachWritableVisualQuantityReadsBackWhatWasWritten) {
  const auto extents = sim_.State<quantity::VisualExtents>(Body());
  extents.Write(Vector3<float>(0.4F, 0.5F, 0.6F));
  EXPECT_FLOAT_EQ(extents.Read().Y(), 0.5F);

  const auto shape = sim_.State<quantity::VisualShape>(Body());
  shape.Write(achilles::domain::math::Scalar<float>(2.0F));
  EXPECT_FLOAT_EQ(shape.Read().Value(), 2.0F);

  const auto pose = sim_.State<quantity::VisualPose>(Body());
  pose.Write(achilles::domain::spatial::Transform<float>(1, 2, 3, 1, 0, 0, 0));
  EXPECT_FLOAT_EQ(pose.Read().Translation().Z(), 3.0F);

  // And the sim keeps them through a step: nothing works them out again.
  sim_.Step(kDt);
  EXPECT_FLOAT_EQ(extents.Read().X(), 0.4F);
  EXPECT_FLOAT_EQ(shape.Read().Value(), 2.0F);
  EXPECT_FLOAT_EQ(pose.Read().Translation().X(), 1.0F);
}
