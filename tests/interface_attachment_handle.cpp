// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Sensor and actuator handles through a real Simulation, on .arow scenes:
// each resolving to its own instance, reading at its kind's rate, restarted
// by a new configuration; an actuator's effort reaching its joint along its
// axis; and the errors an actuator's file raises.
//
// An actuator's effort is seen as the joint's acceleration on the next Step:
// every scene body here (support/sensing_scene.hpp's SceneJoint) is 1 kg with
// 0.1 kg m^2 about each axis, its center of mass on the joint, at rest and
// without gravity, so qdd along each coordinate is that coordinate's
// generalized force over kInertia (angular) or kMass (linear).
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "domain/actuation/dc_motor.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"
#include "interface/writable_handle.hpp"
#include "support/arms_scene.hpp"
#include "support/sensing_scene.hpp"
#include "support/shaft_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::actuation::DcMotor;
using achilles::domain::actuation::DcMotorCommand;
using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::sensing::Gyroscope;
using achilles::interface::AngularActuator;
using achilles::interface::LinearActuator;
using achilles::interface::Simulation;
using achilles::interface::WritableHandleLike;
using achilles::test_support::ActuatorFile;
using achilles::test_support::Archetype;
using achilles::test_support::kArmCopies;
using achilles::test_support::kShaftMotor;
using achilles::test_support::kShaftMotorOneAmpStall;
using achilles::test_support::LoadArms;
using achilles::test_support::LoadShaft;
using achilles::test_support::SceneJoint;
using achilles::test_support::ShaftRate;
using achilles::test_support::TempDir;
using achilles::test_support::WriteArms;
namespace truth = achilles::interface::truth;
namespace quantity = achilles::interface::quantity;

// An actuator's handle is written with its command, as a writable state
// handle is with its value; a sensor's has nothing to write.
static_assert(WritableHandleLike<LinearActuator>);
static_assert(WritableHandleLike<AngularActuator>);
static_assert(!WritableHandleLike<achilles::interface::SensorHandle<
                  achilles::domain::sensing::Encoder>>);

namespace {

constexpr float kDt = 0.002F;
constexpr float kInertia = 0.1F;  // a scene body's, about any axis
constexpr float kMass = 1.0F;     // a scene body's

using SpatialAxis = std::array<float, 6>;  // roll, pitch, yaw, x, y, z
using Effort = std::array<float, 6>;       // one per generalized coordinate

constexpr SpatialAxis kRoll = {1, 0, 0, 0, 0, 0};
constexpr SpatialAxis kPitch = {0, 1, 0, 0, 0, 0};
constexpr SpatialAxis kYaw = {0, 0, 1, 0, 0, 0};
constexpr SpatialAxis kSlideX = {0, 0, 0, 1, 0, 0};

void Steps(Simulation& sim, int count) {
  for (int i = 0; i < count; ++i) {
    sim.Step(kDt);
  }
}

// One actuator: the kind's list, and its config: block's lines.
struct Mount {
  std::string kind;
  std::vector<std::string> config;
};

Mount Angular(const std::string& axis) {
  return {"angular", {"axis: " + axis}};
}
Mount Linear(const std::string& axis) { return {"linear", {"axis: " + axis}}; }

// Writes and loads a rig: one root body ("rig", joint "body") moving along
// `columns`, carrying `mounts` as actuator_0, actuator_1, ... Throws as Init
// does for a bad actuator file.
void LoadRig(
    const TempDir& dir,
    Simulation& sim,
    const std::vector<SpatialAxis>& columns,
    const std::vector<Mount>& mounts
) {
  std::vector<std::string> includes;
  for (std::size_t i = 0; i < mounts.size(); ++i) {
    const std::string name = "actuator_" + std::to_string(i);
    dir.Write(
        name + ".arow",
        ActuatorFile(name, mounts[i].kind, "rig", "body", mounts[i].config)
    );
    includes.push_back(name + ".arow");
  }
  const auto file = dir.Write(
      "rig.arow",
      Archetype(
          "rig", {SceneJoint{.name = "body", .columns = columns}}, includes
      )
  );
  sim.LoadArowFile(file.string());
  sim.Init(1);
}

// Entry `entry` of the rig's actuators, by name.
AngularActuator Torqued(const Simulation& sim, std::size_t entry = 0) {
  return sim.Actuator<truth::Torque>("actuator_" + std::to_string(entry));
}
LinearActuator Forced(const Simulation& sim, std::size_t entry = 0) {
  return sim.Actuator<truth::Force>("actuator_" + std::to_string(entry));
}

// The generalized force the last Step put on `joint`, from its acceleration:
// qdd times the body's inertia along each coordinate (`per_coordinate`).
Effort LastEffort(
    const Simulation& sim,
    const achilles::interface::JointAddress& joint = {"rig", "body"},
    float per_coordinate = kInertia
) {
  const auto qdd = sim.State<const quantity::JointAcceleration>(joint).Read();
  Effort effort{};
  for (std::size_t k = 0; k < effort.size(); ++k) {
    effort[k] = qdd[k] * per_coordinate;
  }
  return effort;
}

void ExpectEffortNear(const Effort& actual, const Effort& expected) {
  for (std::size_t k = 0; k < actual.size(); ++k) {
    EXPECT_NEAR(actual[k], expected[k], 1e-5F) << "coordinate " << k;
  }
}

// What loading the rig throws, which it must.
std::string FailureMessage(
    const std::vector<SpatialAxis>& columns, const std::vector<Mount>& mounts
) {
  TempDir dir;
  Simulation sim;
  try {
    LoadRig(dir, sim, columns, mounts);
  } catch (const std::invalid_argument& e) {
    return e.what();
  }
  ADD_FAILURE() << "loading the rig didn't throw";
  return {};
}

// A copy of `handle`, as a caller keeping its own would make one: what a test
// of copied handles sharing their target needs.
AngularActuator CopyOf(const AngularActuator& handle) { return handle; }

}  // namespace

// ---------------------------------------------------------------------------
// Sensor handles
// ---------------------------------------------------------------------------

// Each copy of an archetype carries its own instance, and a handle reads
// only its own.
TEST(SensorHandle, EachCopyOfAnArchetypeReadsItsOwnInstance) {
  TempDir dir;
  WriteArms(dir);
  Simulation sim;
  LoadArms(dir, sim);
  Steps(sim, 5);
  for (std::size_t copy = 0; copy < kArmCopies; ++copy) {
    const auto reading = sim.Sensor<Gyroscope>("gyro", copy).Read();
    EXPECT_NEAR(reading.value.Z(), 1.0F, 1e-4F) << "copy " << copy;
  }
}

// With no period, each Step is one new reading.
TEST(SensorHandle, EverySampleAdvancesTheSequence) {
  TempDir dir;
  WriteArms(dir);
  Simulation sim;
  LoadArms(dir, sim);
  Steps(sim, 10);
  EXPECT_EQ(sim.Sensor<Gyroscope>("gyro").Read().sequence, 10U);
}

// Between samples a reading is carried forward, not re-taken.
TEST(SensorHandle, APeriodSamplesOnlyThatOften) {
  TempDir dir;
  WriteArms(dir, {"period: 0.01"});  // every 5 ticks of kDt
  Simulation sim;
  LoadArms(dir, sim);
  const auto handle = sim.Sensor<Gyroscope>("gyro");
  Steps(sim, 1);
  const auto first = handle.Read();
  Steps(sim, 4);
  EXPECT_EQ(handle.Read().sequence, first.sequence);
  EXPECT_EQ(handle.Read().sample_time, first.sample_time);
  Steps(sim, 1);
  EXPECT_EQ(handle.Read().sequence, first.sequence + 1);
}

// New settings apply from the next sample, on that copy only.
TEST(SensorHandle, SetConfigReplacesASensorsSettings) {
  TempDir dir;
  WriteArms(dir, {"bias: [0, 0, 0.5]"});
  Simulation sim;
  LoadArms(dir, sim);
  const auto handle = sim.Sensor<Gyroscope>("gyro", 1);
  Steps(sim, 2);
  EXPECT_NEAR(handle.Read().value.Z(), 1.5F, 1e-4F);

  handle.SetConfig(Gyroscope(AttachmentOptions{}, Gyroscope::Params{}));
  Steps(sim, 2);
  EXPECT_NEAR(handle.Read().value.Z(), 1.0F, 1e-4F);
  // Only that instance.
  EXPECT_NEAR(sim.Sensor<Gyroscope>("gyro").Read().value.Z(), 1.5F, 1e-4F);
}

// One seed, one noise sequence: what makes a run reproducible.
TEST(SensorHandle, TheSameSeedGivesTheSameNoise) {
  TempDir dir;
  WriteArms(dir, {"noise_density: 0.01"});
  Simulation first;
  Simulation again;
  LoadArms(dir, first, 3);
  LoadArms(dir, again, 3);
  Steps(first, 3);
  Steps(again, 3);
  const auto a = first.Sensor<Gyroscope>("gyro", 2).Read().value;
  const auto b = again.Sensor<Gyroscope>("gyro", 2).Read().value;
  EXPECT_EQ(a.X(), b.X());
  EXPECT_NE(a.X(), 0.0F);
  // Each instance has its own stream.
  const auto other = first.Sensor<Gyroscope>("gyro").Read().value;
  EXPECT_NE(a.X(), other.X());
}

// ---------------------------------------------------------------------------
// Actuator handles: where the effort goes
// ---------------------------------------------------------------------------

// Apply changes nothing until the next Step runs it.
TEST(ActuatorHandle, EffortLandsOnTheJointsCoordinateNextStep) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kYaw}, {Angular("[0, 0, 1]")});
  Torqued(sim).Apply(3.0F);
  ExpectEffortNear(LastEffort(sim), {});
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {3.0F, 0, 0, 0, 0, 0});
}

// Effort is per unit axis: a longer axis doesn't scale it.
TEST(ActuatorHandle, NormalizesTheAxis) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kYaw}, {Angular("[0, 0, 5]")});
  Torqued(sim).Apply(3.0F);
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {3.0F, 0, 0, 0, 0, 0});
}

// A joint axis that isn't a frame axis: an actuator along that same axis
// drives it fully, and one along a frame axis drives it by the projection.
TEST(ActuatorHandle, ProjectsOntoATiltedJointAxis) {
  TempDir dir;
  Simulation sim;
  LoadRig(
      dir,
      sim,
      {{0, 0.6F, 0.8F, 0, 0, 0}},
      {Angular("[0, 3, 4]"), Angular("[0, 0, 1]")}
  );
  Torqued(sim, 0).Apply(1.0F);
  Torqued(sim, 1).Apply(10.0F);
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {1.0F + 8.0F, 0, 0, 0, 0, 0});
}

// An axis only partly along the joint's freedom is allowed; only that
// component does anything, as with any force on a constrained body.
TEST(ActuatorHandle, AppliesOnlyTheComponentAlongTheFreedom) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kYaw}, {Angular("[1, 0, 1]")});
  Torqued(sim).Apply(2.0F);
  Steps(sim, 1);
  ExpectEffortNear(
      LastEffort(sim), {std::numbers::sqrt2_v<float>, 0, 0, 0, 0, 0}
  );
}

// On a multi-DOF joint one actuator couples into every coordinate its axis
// has a component along (here, a ball joint driven about a diagonal).
TEST(ActuatorHandle, SplitsAcrossEveryCoordinateTheAxisCouplesTo) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kRoll, kPitch, kYaw}, {Angular("[1, 1, 0]")});
  Torqued(sim).Apply(2.0F);
  Steps(sim, 1);
  const float share = std::numbers::sqrt2_v<float>;
  ExpectEffortNear(LastEffort(sim), {share, share, 0, 0, 0, 0});
}

// The linear kind reads the linear half of the subspace (rows x, y, z) --
// a force along a prismatic joint's slide.
TEST(ActuatorHandle, LinearActuatorDrivesAPrismaticJoint) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kSlideX}, {Linear("[1, 0, 0]")});
  Forced(sim).Apply(4.0F);
  Steps(sim, 1);
  ExpectEffortNear(
      LastEffort(sim, {"rig", "body"}, kMass), {4.0F, 0, 0, 0, 0, 0}
  );
}

// A truth effort lasts its Step: the next one starts from nothing.
TEST(ActuatorHandle, AnEffortIsUsedUpByItsStep) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kYaw}, {Angular("[0, 0, 1]")});
  Torqued(sim).Apply(3.0F);
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {3.0F, 0, 0, 0, 0, 0});
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {});
}

// Applies before one Step accumulate -- from one actuator, from a copy of
// it (handles share their target), and from a second actuator on the same
// joint.
TEST(ActuatorHandle, EffortsAccumulateWithinAStep) {
  TempDir dir;
  Simulation sim;
  LoadRig(dir, sim, {kYaw}, {Angular("[0, 0, 1]"), Angular("[0, 0, 1]")});
  AngularActuator first = Torqued(sim, 0);
  AngularActuator copy = CopyOf(first);
  AngularActuator second = Torqued(sim, 1);
  first.Apply(1.0F);
  first.Apply(2.0F);
  copy.Apply(4.0F);
  second.Apply(8.0F);
  Steps(sim, 1);
  ExpectEffortNear(LastEffort(sim), {15.0F, 0, 0, 0, 0, 0});
}

// A handle resolves to its own instance's joint -- with several copies, only
// the targeted one moves.
TEST(ActuatorHandle, DrivesOnlyItsOwnInstance) {
  TempDir dir;
  dir.Write(
      "push.arow",
      ActuatorFile("push", "angular", "arm", "link", {"axis: [0, 0, 1]"})
  );
  dir.Write(
      "arm.arow",
      "copies: 3\n" + Archetype(
                          "arm",
                          {SceneJoint{.name = "link", .dof = 2}},
                          {"push.arow"},
                          "world",
                          "world"
                      )
  );
  const auto file = dir.Write(
      "world.arow",
      Archetype("world", {SceneJoint{.name = "world"}}, {"arm.arow"})
  );
  Simulation sim;
  sim.LoadArowFile(file.string());
  sim.Init(1);

  constexpr std::size_t kTarget = 1;
  sim.Actuator<truth::Torque>("push", kTarget).Apply(1.0F);
  Steps(sim, 1);
  for (std::size_t copy = 0; copy < 3; ++copy) {
    const float expected = copy == kTarget ? 1.0F : 0.0F;
    EXPECT_NEAR(LastEffort(sim, {"arm", "link", copy})[0], expected, 1e-5F)
        << "copy " << copy;
  }
}

// ---------------------------------------------------------------------------
// Actuator handles: a bad actuator file
// ---------------------------------------------------------------------------

// The two kinds read different halves of S, so each is rejected on a joint
// that only has freedom in the other half.
TEST(ActuatorHandle, FailsInitWhenTheKindDoesNotMatchTheJoint) {
  TempDir linear_dir;
  Simulation linear;
  EXPECT_THROW(
      LoadRig(linear_dir, linear, {kYaw}, {Linear("[0, 0, 1]")}),
      std::invalid_argument
  );
  TempDir angular_dir;
  Simulation angular;
  EXPECT_THROW(
      LoadRig(angular_dir, angular, {kSlideX}, {Angular("[1, 0, 0]")}),
      std::invalid_argument
  );
}

// An axis the joint can't move along at all would be an actuator that
// silently does nothing.
TEST(ActuatorHandle, FailsInitOnAnAxisOrthogonalToEveryFreedom) {
  TempDir dir;
  Simulation sim;
  EXPECT_THROW(
      LoadRig(dir, sim, {kYaw}, {Angular("[1, 0, 0]")}), std::invalid_argument
  );
}

// A zero axis has no direction to normalize to.
TEST(ActuatorHandle, FailsInitOnAZeroAxis) {
  TempDir dir;
  Simulation sim;
  EXPECT_THROW(
      LoadRig(dir, sim, {kYaw}, {Angular("[0, 0, 0]")}), std::invalid_argument
  );
}

// A truth actuator is exact, so it takes no error settings.
TEST(ActuatorHandle, ATruthActuatorRejectsErrorSettings) {
  TempDir dir;
  Simulation sim;
  EXPECT_THROW(
      LoadRig(
          dir, sim, {kYaw}, {Mount{"angular", {"axis: [0, 0, 1]", "bias: 1"}}}
      ),
      std::invalid_argument
  );
}

// What's reported for any bad actuator names it, whatever its kind rejected.
TEST(ActuatorHandle, ErrorsNameTheActuator) {
  EXPECT_NE(
      FailureMessage({kYaw}, {Angular("[0, 0, 0]")}).find("'actuator_0'"),
      std::string::npos
  );
  EXPECT_NE(
      FailureMessage(
          {kYaw}, {Mount{"angular", {"axis: [0, 0, 1]", "nope: 1"}}}
      ).find("actuator 'actuator_0': unknown"),
      std::string::npos
  );
  EXPECT_NE(
      FailureMessage(
          {kYaw}, {Mount{"dc_motor", {"axis: [0, 0, 1]"}}}
      ).find("actuator 'actuator_0': DcMotor"),
      std::string::npos
  );
}

// ---------------------------------------------------------------------------
// Actuator handles: reading, rate and configuration
// ---------------------------------------------------------------------------

// Before the first Step there's no output, just its zero start.
TEST(ActuatorHandle, ReadIsEmptyUntilTheFirstStep) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "dc_motor", kShaftMotor);
  const auto motor = sim.Actuator<DcMotor>("shaft_motor");
  EXPECT_EQ(motor.Read().sequence, 0U);
  EXPECT_EQ(motor.Read().value.effort, 0.0F);
}

// What the joint got, and what the kind's own feedback (a driver's current)
// reports.
TEST(ActuatorHandle, ReadReportsTheEffortAndTheKindsOwnFeedback) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "dc_motor", kShaftMotor);
  const auto motor = sim.Actuator<DcMotor>("shaft_motor");
  motor.Write(DcMotorCommand::Current(1.0F));
  Steps(sim, 1);
  const auto reading = motor.Read();
  EXPECT_EQ(reading.sequence, 1U);
  EXPECT_EQ(reading.sample_time, 0.0);
  EXPECT_NEAR(reading.value.effort, kShaftMotorOneAmpStall, 1e-4F);
  EXPECT_FLOAT_EQ(reading.value.current, 1.0F);
}

// Sampled at the tick's starting state, so it stamps that tick's time.
TEST(ActuatorHandle, UpdatesAreStampedWithTheSimClock) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "dc_motor", kShaftMotor);
  const auto motor = sim.Actuator<DcMotor>("shaft_motor");
  Steps(sim, 4);
  EXPECT_NEAR(motor.Read().sample_time, 3.0 * kDt, 1e-6);
  EXPECT_NEAR(sim.Time(), 4.0 * kDt, 1e-6);
  EXPECT_EQ(sim.StepCount(), 4U);
}

// A new command waits for the next update, and until then the last effort
// keeps pushing -- a driver between control cycles.
TEST(ActuatorHandle, APeriodHoldsTheEffortBetweenUpdates) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "dc_motor", kShaftMotor + "  period: 0.01\n");
  const auto motor = sim.Actuator<DcMotor>("shaft_motor");
  motor.Write(DcMotorCommand::Current(1.0F));
  Steps(sim, 1);
  EXPECT_EQ(motor.Read().sequence, 1U);

  motor.Write(DcMotorCommand::Current(2.0F));
  const float rate_before = ShaftRate(sim);
  Steps(sim, 4);
  EXPECT_EQ(motor.Read().sequence, 1U);
  EXPECT_FLOAT_EQ(motor.Read().value.current, 1.0F);
  EXPECT_GT(ShaftRate(sim), rate_before);

  Steps(sim, 1);
  EXPECT_EQ(motor.Read().sequence, 2U);
  EXPECT_FLOAT_EQ(motor.Read().value.current, 2.0F);
}

// An actuator's noise is reproducible from the seed too.
TEST(ActuatorHandle, TheSameSeedGivesTheSameNoise) {
  const auto noisy_effort = [](std::uint64_t seed) {
    TempDir dir;
    Simulation sim;
    LoadShaft(dir, sim, "dc_motor", kShaftMotor + "  noise_sigma: 0.5\n", seed);
    Steps(sim, 3);
    return sim.Actuator<DcMotor>("shaft_motor").Read().value.effort;
  };
  EXPECT_EQ(noisy_effort(4), noisy_effort(4));
  EXPECT_NE(noisy_effort(4), noisy_effort(5));
}

// Replaced, it starts over: its command is gone and it updates again.
TEST(ActuatorHandle, SetConfigStartsAnActuatorOver) {
  TempDir dir;
  Simulation sim;
  LoadShaft(dir, sim, "dc_motor", kShaftMotor);
  const auto motor = sim.Actuator<DcMotor>("shaft_motor");
  motor.Write(DcMotorCommand::Current(1.0F));
  Steps(sim, 3);

  motor.SetConfig(motor.Config());
  EXPECT_EQ(motor.Read().sequence, 0U);
  Steps(sim, 1);
  EXPECT_EQ(motor.Read().sequence, 1U);
  EXPECT_FLOAT_EQ(motor.Read().value.current, 0.0F);
}
