// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/interface/simulation.hpp.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/aba/aba_step.hpp"
#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/actuation/dc_motor.hpp"
#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "engine/allocation/sim_allocator.hpp"
#include "interface/archetype_loader.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/sim_config.hpp"
#include "interface/simulation.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "support/aba_reference.hpp"
#include "support/arms_scene.hpp"
#include "support/sensing_scene.hpp"
#include "support/shaft_scene.hpp"
#include "support/temp_dir.hpp"
#include "util/simd_ops.hpp"

using achilles::algorithms::Acceleration;
using achilles::algorithms::InertiaOperator;
using achilles::algorithms::MathematicalT;
using achilles::algorithms::Matrix6x6;
using achilles::algorithms::Transform;
using achilles::algorithms::Vector3;
using achilles::algorithms::Vector6;
using achilles::algorithms::Velocity;
using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::aba::ABAField;
using achilles::algorithms::aba::ABAStep;
using achilles::domain::archetype::Archetype;
using achilles::engine::allocation::SimAllocator;
using achilles::interface::AngularActuator;
using achilles::interface::LinearActuator;
using achilles::interface::LoadArchetypes;
using achilles::interface::SimConfig;
using achilles::interface::Simulation;
using achilles::policy::ordering::TopologicalOrdering;
using achilles::test_support::AccumulateAbaInertia;
using achilles::test_support::ComputeAbaAcceleration;
using achilles::test_support::ComputeAbaVelocity;
using achilles::test_support::RevoluteZSubspace;
using achilles::test_support::TempDir;
namespace scene = achilles::test_support;

using B = MathematicalT;

namespace {

// Same revolute-Z-about-slot-0 joint tests/support/aba_reference.hpp's own
// RevoluteZSubspace/DOF0ActiveMask/SimpleInertia describe, as the body of
// one joint's `fields:` block -- shared by both the single-joint archetype
// (MakeRevoluteZArow) and the multi-archetype chain
// (MultiArchetypeChainAcrossIncludedArowFilesPropagatesVelocityExactly)
// below, so both build the exact same physical joint. Flattened row-major
// (Matrix::operator()(i,j) == data_[i*N+j], see domain/math/matrix.hpp), so
// entry (2, 0) lands at flat index 12; rotation is [w,x,y,z] (Quaternion::
// ToTuple() is (W(),X(),Y(),Z()), scalar-first -- see
// domain/archetype/archetype.hpp), so identity is [1,0,0,0], not [0,0,0,1].
std::string RevoluteZFieldsYaml(float q0, float qd0 = 0.0F, int mask = 1) {
  std::ostringstream out;
  // joint_position is x_joint itself (an SE(3) pose), not a raw
  // generalized coordinate -- q0 is a yaw angle about Z (this joint's own
  // subspace axis), so its equivalent pose is a pure Z-rotation, written
  // out here as the same [tx,ty,tz, qw,qx,qy,qz] leaf order
  // domain/archetype/archetype.hpp's own comment describes for a Transform
  // field.
  float half_q0 = q0 * 0.5F;
  out << "      joint_subspace: [0,0,0,0,0,0,0,0,0,0,0,0,"
         "1,"
         "0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]\n"
      << "      joint_activation_mask: [" << mask << "]\n"
      << "      fixed_joint_transform: [0,0,0, 1,0,0,0]\n"
      << "      rigid_body_inertia: [2, 0,0,0, 2,3,4, 0,0,0]\n"
      << "      joint_position: [0,0,0, " << std::cos(half_q0) << ", 0,0, "
      << std::sin(half_q0) << "]\n"
      << "      joint_velocity: [" << qd0 << ", 0,0,0,0,0]\n";
  return out.str();
}

// A single-joint, single-archetype .arow file using RevoluteZFieldsYaml --
// this is what makes every test below that uses it exercise the *real*
// LoadArchetypes/SimAllocator path (see interface/archetype_loader.hpp)
// rather than a hand-built Archetype the way algorithms_aba_aba_step.cpp's
// own tests do -- and, since the physical setup is identical to that
// file's, a real Simulation's own output can be checked against the exact
// same tests/support/aba_reference.hpp helpers those tests use.
std::string MakeRevoluteZArow(float q0, float qd0 = 0.0F, int mask = 1) {
  std::ostringstream out;
  out << "archetype: base\n"
         "joints:\n"
         "  - name: joint\n"
         "    fields:\n"
      << RevoluteZFieldsYaml(q0, qd0, mask);
  return out.str();
}

// MakeRevoluteZArow with a `yaw` actuator about the joint's own Z axis -- the
// only way torque reaches the joint -- written beside it.
std::filesystem::path WriteRevoluteZWithYaw(
    const TempDir& dir,
    float q0,
    float qd0 = 0.0F,
    const std::string& extra_fields = ""
) {
  dir.Write(
      "yaw.arow",
      "actuator: yaw\nkind: angular\n"
      "attach: {archetype: base, joint: joint}\n"
      "config:\n  axis: [0, 0, 1]\n"
  );
  return dir.Write(
      "base.arow",
      "includes: [yaw.arow]\n" + MakeRevoluteZArow(q0, qd0) + extra_fields
  );
}

// A Simulation loaded and initialized from a single real revolute-Z .arow
// file -- the common setup every test below starts from.
Simulation MakeInitializedSim(const TempDir& dir, float q0, float qd0 = 0.0F) {
  std::filesystem::path file = WriteRevoluteZWithYaw(dir, q0, qd0);
  Simulation sim;
  sim.LoadArowFile(file.string());
  sim.Init();
  return sim;
}

AngularActuator Yaw(const Simulation& sim) {
  return sim.Actuator<achilles::interface::truth::Torque>("yaw");
}

Transform WorldTransform(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kWorldTransform, B>(0);
}

Velocity SpatialVelocity(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kSpatialVelocity, B>(0);
}

Acceleration SpatialAcceleration(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kSpatialAcceleration, B>(0);
}

// Reads kJointPosition/kJointVelocity back through ABA's OWN view --
// deliberately not through Euler's own View type -- so a passing
// assertion against these actually proves the SharedAs wiring
// (algorithms/shared_slots.hpp) is doing its job: if kJointVelocity/
// kJointPosition weren't shared, ABA's own view would never see Euler's
// writes and would stay frozen at whatever the archetype originally
// populated.
Transform JointPosition(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kJointPosition, B>(0);
}

Velocity JointVelocityField(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kJointVelocity, B>(0);
}

::testing::AssertionResult BatchTrue(const auto& mask) {
  if (achilles::util::AllTrue(mask)) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << "not all lanes true";
}

::testing::AssertionResult BatchApprox(const auto& lhs, const auto& rhs) {
  return BatchTrue(lhs.IsApprox(rhs));
}

// Real archetype-driven Populate() only ever writes the *real* row(s) a
// .arow file actually declares -- every other raw row sharing that same
// SIMD lane group is genuine padding (SeedPadding's own PaddingSeed()
// value, e.g. Velocity::Zero()), not "the same scenario copied into every
// lane" the way algorithms_aba_aba_step.cpp's own PopulateRevoluteZJoint
// gets away with (it Store<Field, batch>()s one broadcast value straight
// into every lane of a group by construction). A tests/support/
// aba_reference.hpp reference call, by contrast, always broadcasts its
// scalar inputs (via B(x)) uniformly across all 4 lanes. So a real
// Simulation's batched output and a broadcast reference agree on lane 0
// (the one real joint) but generally do NOT agree on the other, genuinely-
// padding lanes -- comparing the whole batch via IsApprox/AllTrue the way
// BatchApprox above does is only valid when both sides are known to be
// uniform across lanes (e.g. comparing a real result against itself, or
// against another real result from the same population path). Whenever
// one side is a broadcast reference, this lane-0-only comparison is the
// correct one.
bool Lane0True(const auto& mask) {
  if constexpr (requires { mask.get(0); }) {
    return mask.get(0);
  } else {
    return mask;
  }
}

// The single real joint's rotation angle about Z (its own axis -- see
// RevoluteZFieldsYaml), read through the scalar row-0 Load.
float JointAngleZ(Simulation& sim) {
  auto q = sim.Context()
               .ViewFor<ABAAlgorithm>()
               .Load<ABAField::kJointPosition, float>(0);
  return 2.0F * std::atan2(q.Rotation().Z(), q.Rotation().W());
}

::testing::AssertionResult Lane0Approx(const auto& lhs, const auto& rhs) {
  if (Lane0True(lhs.IsApprox(rhs))) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << "lane 0 not approximately equal";
}

}  // namespace

// A missing scene file surfaces as the loader's own error.
TEST(Simulation, LoadArowFileThrowsForAMissingFile) {
  Simulation sim;
  EXPECT_THROW(
      sim.LoadArowFile("/nonexistent/path/does_not_exist.arow"),
      achilles::interface::ArchetypeLoadError
  );
}

// A valid file loads without throwing.
TEST(Simulation, LoadArowFileLoadsARealFile) {
  TempDir dir;
  std::filesystem::path file = dir.Write("base.arow", MakeRevoluteZArow(0.3F));

  Simulation sim;
  EXPECT_NO_THROW(sim.LoadArowFile(file.string()));
}

// A real, but structurally invalid, .arow file (no `archetype:` key --
// see interface_archetype_loader.cpp's own
// LoadArchetypes.ThrowsWhenArchetypeKeyIsMissing for the same case exercised
// directly) must come back as a load failure through Simulation too, and
// Init() afterward must still see no archetypes loaded rather than
// whatever partial state a failed parse might have left behind.
TEST(Simulation, MalformedArowFileFailsToLoadAndInitStillFails) {
  TempDir dir;
  std::filesystem::path file = dir.Write("bad.arow", R"(
joints:
  - name: mount
    fields: { x: [0] }
)");

  Simulation sim;
  EXPECT_THROW(
      sim.LoadArowFile(file.string()), achilles::interface::ArchetypeLoadError
  );
  EXPECT_THROW(sim.Init(), std::runtime_error);
}

// A missing config file isn't an error: LoadSimConfig falls back to
// SimConfig::Default() with a warning (see interface_sim_config_loader.cpp).
TEST(Simulation, LoadConfigFileFallsBackForAMissingFile) {
  Simulation sim;
  EXPECT_NO_THROW(sim.LoadConfigFile("/nonexistent/path/does_not_exist.yaml"));
}

// Init with no scene has nothing to build.
TEST(Simulation, InitThrowsWithoutLoadingAnArowFileFirst) {
  Simulation sim;
  EXPECT_THROW(sim.Init(), std::runtime_error);
}

// Stepping before Init throws rather than reading an empty state.
TEST(Simulation, StepThrowsBeforeInit) {
  Simulation sim;
  EXPECT_THROW(sim.Step(0.1F), std::runtime_error);
}

// Full stack: a real .arow file, loaded through the real LoadArchetypes,
// allocated by the real SimAllocatorForT<RegisteredAlgorithms>, stepped
// through the real ABAStep -- verifies the joint's own nonzero initial
// position actually reaches kWorldTransform as a nonzero rotation, proving
// every layer (archetype loading, allocation, View construction, the
// engine::op_invoker::Step dispatch, ABAStep's own strided traversal) is wired
// together correctly end to end, not just that each layer works in
// isolation (which algorithms_aba_aba_step.cpp,
// engine_allocation_sim_allocator.cpp, etc. already cover).
TEST(Simulation, LoadInitAndStepProduceARealNonzeroWorldTransform) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.3F);
  sim.Step(0.0F);

  EXPECT_FALSE(
      achilles::util::AllTrue(WorldTransform(sim).Rotation().IsIdentity())
  );
}

// At rest (q=0, qd=0), no gravity, no torque: a system already in
// equilibrium must stay in equilibrium, through the real full stack --
// the same property algorithms_aba_aba_step.cpp's AtRestStaysAtRest proves
// directly against a hand-built Archetype.
TEST(Simulation, AtRestStaysAtRestThroughTheRealStack) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.Step(0.0F);

  EXPECT_TRUE(BatchApprox(
      WorldTransform(sim).Translation(), Transform::Identity().Translation()
  ));
  EXPECT_TRUE(BatchTrue(SpatialVelocity(sim).IsZero()));
  EXPECT_TRUE(BatchTrue(SpatialAcceleration(sim).IsZero()));
}

// A nonzero initial joint velocity, with q=0 (so the fixed_joint_transform-
// composed x_up is exactly identity) and no gravity, must reach
// kSpatialVelocity exactly: v = x_up^-1.Apply(v_parent=0) + S*qd == qd's own
// slot-0 value read straight through, with no parent contribution to muddy
// the comparison -- checked against tests/support/aba_reference.hpp's own
// ComputeAbaVelocity, called directly with the same (v_parent, q, qd), so
// this is an exact equality, not just "changed to something nonzero".
TEST(Simulation, NonzeroVelocityFromArowProducesTheExactSpatialVelocity) {
  TempDir dir;
  Velocity qd0(Vector3(B(0.5F), B(0.0F), B(0.0F)), Vector3::Zero());
  Simulation sim = MakeInitializedSim(dir, 0.0F, 0.5F);
  sim.Step(0.0F);

  auto reference =
      ComputeAbaVelocity(Transform::Identity(), Velocity::Zero(), B(0.0F), qd0);
  ASSERT_FALSE(achilles::util::AllTrue(reference.v.IsZero()))
      << "Test premise violated: qd0 produced zero velocity.";
  EXPECT_TRUE(Lane0Approx(SpatialVelocity(sim), reference.v));
}

// No LoadConfigFile call at all -- Simulation's own default-constructed
// SimConfig (world_base_transform=Identity, base_velocity=Zero,
// base_acceleration=Zero) must mean no gravity reaches a joint at rest.
TEST(Simulation, NoConfigFileMeansZeroGravityAtRest) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.Step(0.0F);

  EXPECT_TRUE(BatchTrue(SpatialAcceleration(sim).IsZero()));
}

// A real sim_config.yaml's own base_acceleration must reach a joint at rest
// as a nonzero kSpatialAcceleration -- proving LoadConfigFile's real,
// LoadSimConfig-parsed value actually flows into ABAStep::Step's own
// sim_config argument through Simulation::Step, not just that it parses.
// The reference chain (ComputeAbaVelocity -> AccumulateAbaInertia ->
// ComputeAbaAcceleration) mirrors exactly what a single real joint's
// Step passes do, so this is an exact comparison.
TEST(Simulation, GravityFromConfigFileProducesTheExactAcceleration) {
  TempDir dir;
  std::filesystem::path config_file = dir.Write("config.yaml", R"(
base_acceleration:
  angular: [0, 0, 0]
  linear: [0, 0, -9.8]
)");
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.LoadConfigFile(config_file.string());
  sim.Step(0.0F);

  Acceleration gravity(Vector3::Zero(), Vector3(B(0.0F), B(0.0F), B(-9.8F)));
  auto velocity =
      ComputeAbaVelocity(Transform::Identity(), Velocity::Zero(), B(0.0F));
  InertiaOperator<false> i_a_base = InertiaOperator<false>::Zero();
  achilles::algorithms::Force p_base = achilles::algorithms::Force::Zero();
  auto inertia = AccumulateAbaInertia(
      velocity,
      achilles::algorithms::Force(Vector3::Zero(), Vector3::Zero()),
      i_a_base,
      p_base
  );
  Acceleration expected =
      ComputeAbaAcceleration(inertia, velocity.x_up, velocity.c, gravity);
  ASSERT_FALSE(achilles::util::AllTrue(expected.IsZero()))
      << "Test premise violated: gravity produced zero acceleration.";

  EXPECT_TRUE(Lane0Approx(SpatialAcceleration(sim), expected));
}

// LoadConfigFile can run *after* Init() -- config_ is read fresh by every
// Step() call (SimContext::Step takes it by parameter, never snapshotted
// at Init time), so loading a real gravity config between Init() and
// Step() must still reach that Step() call.
TEST(Simulation, ConfigFileLoadedAfterInitStillAffectsStep) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);

  std::filesystem::path config_file = dir.Write("config.yaml", R"(
base_acceleration:
  linear: [0, 0, -9.8]
)");
  sim.LoadConfigFile(config_file.string());
  sim.Step(0.0F);

  EXPECT_FALSE(achilles::util::AllTrue(SpatialAcceleration(sim).IsZero()));
}

// world_base_transform from a real config file, with q=0 (x_up == Identity),
// must reach kWorldTransform exactly unchanged: x_world = x_world_parent *
// x_up == x_world_parent == the configured base transform.
TEST(
    Simulation, WorldBaseTransformFromConfigComposesExactlyIntoWorldTransform
) {
  TempDir dir;
  std::filesystem::path config_file = dir.Write("config.yaml", R"(
world_base_transform:
  translation: [1, 2, 3]
  rotation: [1, 0, 0, 0]
)");
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.LoadConfigFile(config_file.string());
  sim.Step(0.0F);

  Vector3 expected_translation(B(1.0F), B(2.0F), B(3.0F));
  EXPECT_TRUE(
      BatchApprox(WorldTransform(sim).Translation(), expected_translation)
  );
}

// base_velocity from a real config file, with q=0 and qd=0 (so the joint
// contributes nothing of its own), must reach kSpatialVelocity exactly
// unchanged: v = x_up^-1.Apply(v_base) + S*qd(=0) == v_base (x_up ==
// Identity).
TEST(Simulation, BaseVelocityFromConfigComposesExactlyIntoSpatialVelocity) {
  TempDir dir;
  std::filesystem::path config_file = dir.Write("config.yaml", R"(
base_velocity:
  linear: [1, 0, 0]
)");
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.LoadConfigFile(config_file.string());
  sim.Step(0.0F);

  Velocity expected(Vector3::Zero(), Vector3(B(1.0F), B(0.0F), B(0.0F)));
  EXPECT_TRUE(Lane0Approx(SpatialVelocity(sim), expected));
}

// A nonzero torque must change the resulting acceleration relative to the
// same joint with zero torque -- proving torque genuinely reaches
// PropagateInertiaOp's own `u = tau - S^T p` through the real stack, not
// just that Step() runs.
TEST(Simulation, TorqueChangesAcceleration) {
  TempDir no_torque_dir;
  Simulation no_torque = MakeInitializedSim(no_torque_dir, 0.0F);
  no_torque.Step(0.0F);

  TempDir torque_dir;
  Simulation with_torque = MakeInitializedSim(torque_dir, 0.0F);
  Yaw(with_torque).Apply(5.0F);
  with_torque.Step(0.0F);

  EXPECT_FALSE(achilles::util::AllTrue(
      SpatialAcceleration(no_torque).IsApprox(SpatialAcceleration(with_torque))
  ));
}

// Proves the SharedAs wiring between ABA and Euler
// (algorithms/shared_slots.hpp) actually connects the three algorithms into one
// real pipeline, rather than each carving its own private, unconnected copy of
// kJointVelocity/kJointPosition/kJointAcceleration -- reading
// kJointPosition/kJointVelocity back through ABA's OWN view (see
// JointPosition/JointVelocityField above) after real Step() calls must
// reflect Euler's writes, not the archetype's original populated
// values.
//
// For this joint (a diagonal inertia -- SimpleInertia in
// aba_reference.hpp -- spun about its own principal Z axis by a constant
// torque, starting at rest), the bias/Coriolis term is exactly zero
// regardless of velocity -- NonzeroVelocityFromArowProducesTheExact
// SpatialVelocity above establishes the same fact for qd0 != 0/tau0 == 0
// -- so qdd is the same constant on every tick. That lets this test
// predict both kJointVelocity and kJointPosition after two real ticks
// from one independently computed qdd (via the same aba_reference
// helpers GravityFromConfigFileProducesTheExactAcceleration above uses),
// without re-deriving ABA's own math per tick.
TEST(
    Simulation, PositionAndVelocityIntegrateAcrossRealTicksThroughSharedFields
) {
  TempDir dir;
  constexpr float kTau0 = 5.0F;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  AngularActuator actuator = Yaw(sim);

  Matrix6x6 s = RevoluteZSubspace();
  auto velocity =
      ComputeAbaVelocity(Transform::Identity(), Velocity::Zero(), B(0.0F));
  InertiaOperator<false> i_a_base = InertiaOperator<false>::Zero();
  achilles::algorithms::Force p_base = achilles::algorithms::Force::Zero();
  achilles::algorithms::Force tau(
      Vector3(B(kTau0), B(0.0F), B(0.0F)), Vector3::Zero()
  );
  auto inertia = AccumulateAbaInertia(velocity, tau, i_a_base, p_base);
  // ComputeAbaAcceleration returns the full SPATIAL acceleration `a`
  // (kSpatialAcceleration = a_pre + S*qdd), not the generalized qdd Euler's ops
  // actually consume as kJointAcceleration/read via S themselves --
  // RevoluteZSubspace's single nonzero entry (row 2, column 0, see its
  // own comment) means that lift is exactly 1:1, so the generalized
  // value is recovered losslessly from a's own angular-Z component
  // rather than re-deriving D_inv/U by hand here.
  Acceleration spatial_a_expected = ComputeAbaAcceleration(
      inertia, velocity.x_up, velocity.c, Acceleration::Zero()
  );
  Acceleration qdd_expected(
      Vector3(spatial_a_expected.Angular().Z(), B(0.0F), B(0.0F)),
      Vector3::Zero()
  );
  ASSERT_FALSE(achilles::util::AllTrue(qdd_expected.IsZero()))
      << "Test premise violated: torque produced zero acceleration.";

  constexpr float kDt = 0.1F;
  actuator.Apply(kTau0);
  sim.Step(kDt);

  Velocity qd_after_1(qdd_expected.AsVector6() * B(kDt));
  Transform x_after_1 =
      Transform::Identity() *
      Transform::Exp(Velocity(s * qd_after_1.AsVector6()) * B(kDt));

  EXPECT_TRUE(Lane0Approx(JointVelocityField(sim), qd_after_1));
  EXPECT_TRUE(
      Lane0Approx(JointPosition(sim).Translation(), x_after_1.Translation())
  );
  EXPECT_TRUE(Lane0Approx(JointPosition(sim).Rotation(), x_after_1.Rotation()));

  actuator.Apply(kTau0);
  sim.Step(kDt);

  Velocity qd_after_2(
      qd_after_1.AsVector6() + qdd_expected.AsVector6() * B(kDt)
  );
  Transform x_after_2 =
      x_after_1 * Transform::Exp(Velocity(s * qd_after_2.AsVector6()) * B(kDt));

  EXPECT_TRUE(Lane0Approx(JointVelocityField(sim), qd_after_2));
  EXPECT_TRUE(
      Lane0Approx(JointPosition(sim).Translation(), x_after_2.Translation())
  );
  EXPECT_TRUE(Lane0Approx(JointPosition(sim).Rotation(), x_after_2.Rotation()));

  // And, concretely: the pose must have visibly moved further on tick 2
  // than tick 1 -- proving accumulation across ticks, not e.g. an
  // unshared, private-per-algorithm kJointPosition leaving ABA's own view
  // frozen at its archetype-populated initial value.
  EXPECT_FALSE(achilles::util::AllTrue(
      JointPosition(sim).Rotation().IsApprox(x_after_1.Rotation())
  ));
}

// ABA solves for acceleration directly -- it doesn't integrate over time --
// so `dt` is declared but never read (see ABAStep::Step's own comment).
// Two otherwise-identical simulations stepped with wildly different dt
// values must produce bit-for-bit the same acceleration through the real
// full stack, not just when calling ABAStep::Step directly.
TEST(Simulation, DtDoesNotAffectTheAbaResult) {
  TempDir dir_a;
  Simulation short_dt = MakeInitializedSim(dir_a, 0.3F, 0.5F);
  short_dt.Step(0.001F);

  TempDir dir_b;
  Simulation long_dt = MakeInitializedSim(dir_b, 0.3F, 0.5F);
  long_dt.Step(50.0F);

  EXPECT_TRUE(
      BatchApprox(SpatialAcceleration(short_dt), SpatialAcceleration(long_dt))
  );
}

// Two independently constructed, independently loaded Simulations, given
// byte-identical .arow content, must produce byte-identical results --
// the real full stack (parsing, allocation, layout, Step) has no hidden
// nondeterminism (uninitialized reads, unordered-map iteration leaking
// into results, etc.).
TEST(
    Simulation, TwoIndependentSimulationsFromTheSameArowProduceIdenticalResults
) {
  TempDir dir_a;
  Simulation sim_a = MakeInitializedSim(dir_a, 0.3F, 0.5F);
  sim_a.Step(0.1F);

  TempDir dir_b;
  Simulation sim_b = MakeInitializedSim(dir_b, 0.3F, 0.5F);
  sim_b.Step(0.1F);

  EXPECT_TRUE(BatchApprox(
      WorldTransform(sim_a).Translation(), WorldTransform(sim_b).Translation()
  ));
  EXPECT_TRUE(BatchApprox(SpatialVelocity(sim_a), SpatialVelocity(sim_b)));
  EXPECT_TRUE(
      BatchApprox(SpatialAcceleration(sim_a), SpatialAcceleration(sim_b))
  );
}

// Step() must be usable more than once in a row -- the shape a real
// simulation loop actually calls it in -- and, since ABA re-derives
// everything from the view's current state each call (nothing carries over
// except what PropagateInertiaOp::Initialize deliberately resets), stepping
// twice with the same unchanged input must reproduce the same result.
TEST(Simulation, StepCanBeCalledRepeatedlyWithConsistentResults) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.3F);

  sim.Step(0.1F);
  Transform after_first = WorldTransform(sim);
  Acceleration accel_after_first = SpatialAcceleration(sim);

  sim.Step(0.1F);
  EXPECT_TRUE(
      BatchApprox(WorldTransform(sim).Translation(), after_first.Translation())
  );
  EXPECT_TRUE(BatchApprox(SpatialAcceleration(sim), accel_after_first));
}

// LoadArowFile + Init() can be called again on the same Simulation with a
// *different* file -- Init() must rebuild state_ from the newly loaded
// archetypes, not retain anything from the first Init(). The reloaded
// sim's own result must match a fresh Simulation built directly from the
// second file, proving the reload is a genuine rebuild and not stale state
// bleeding through.
TEST(Simulation, ReloadingADifferentArowFileAndReinitializingUsesTheNewData) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.3F);
  sim.Step(0.0F);
  Transform first_world = WorldTransform(sim);

  std::filesystem::path second_file =
      dir.Write("second.arow", MakeRevoluteZArow(1.2F));
  sim.LoadArowFile(second_file.string());
  sim.Init();
  sim.Step(0.0F);

  TempDir fresh_dir;
  Simulation fresh = MakeInitializedSim(fresh_dir, 1.2F);
  fresh.Step(0.0F);

  EXPECT_FALSE(achilles::util::AllTrue(
      WorldTransform(sim).Rotation().IsApprox(first_world.Rotation())
  ));
  EXPECT_TRUE(BatchApprox(
      WorldTransform(sim).Translation(), WorldTransform(fresh).Translation()
  ));
}

// A real, *multi-archetype* .arow scenario: "base" (root, one joint,
// "mount") and "child" (one joint, "hub", attached to base's own mount via
// a real `includes`/`attach` pair across two separate files -- the same
// mechanism interface_archetype_loader.cpp's own
// LoadArchetypes.RecursiveIncludeAndBroadcastAttachToSingleParentInstance
// exercises directly). Simulation itself has no way to say "give me the
// View index for this specific joint" (it keeps the JointLayout inside its
// SimContext but doesn't expose it), so this test goes around Simulation and
// builds the SimAllocator directly from the same real LoadArchetypes(...)
// output Simulation::LoadArowFile would produce, giving it
// LayoutFor<TopologicalOrdering>().ToSorted(...) to resolve each joint's own
// real row exactly -- not a guessed index, and not a scan. LoadArchetypes' own
// contract (root archetype first) plus ToSorted give an exact, verified row for
// each of the two real joints.
TEST(
    Simulation,
    MultiArchetypeChainAcrossIncludedArowFilesPropagatesVelocityExactly
) {
  TempDir dir;
  dir.Write(
      "base.arow",
      "archetype: base\n"
      "joints:\n"
      "  - name: mount\n"
      "    fields:\n" +
          RevoluteZFieldsYaml(0.0F, 0.5F)
  );
  std::filesystem::path child_file = dir.Write(
      "child.arow",
      "archetype: child\n"
      "includes: [base.arow]\n"
      "attach: {archetype: base, joint: mount}\n"
      "joints:\n"
      "  - name: hub\n"
      "    fields:\n" +
          RevoluteZFieldsYaml(0.0F, 0.0F)
  );

  std::vector<Archetype> archetypes = LoadArchetypes(child_file);
  ASSERT_EQ(archetypes.size(), 2U);
  ASSERT_EQ(archetypes[0].name, "base");
  ASSERT_EQ(archetypes[1].name, "child");

  SimAllocator<ABAAlgorithm> sim{
      achilles::domain::archetype::ArchetypeSet(archetypes)
  };
  auto view = sim.ViewFor<ABAAlgorithm>();
  const auto& layout = sim.LayoutFor<TopologicalOrdering>();
  std::size_t lane = B::size;
  std::size_t root_group = layout.ToSorted(0, 0) / lane;
  std::size_t child_group = layout.ToSorted(1, 0) / lane;
  ASSERT_NE(root_group, child_group);

  SimConfig sim_config;
  ABAStep::Step(sim.SimContext(), sim_config, 0.0F);

  // Same reference as PropagatesThroughTwoJointChain
  // (algorithms_aba_aba_step.cpp): joint 0's own nonzero qd, joint 1's
  // v_parent read as joint 0's real output, identity x_up throughout ->
  // joint 1's v must come out exactly equal to joint 0's.
  Velocity qd0(Vector3(B(0.5F), B(0.0F), B(0.0F)), Vector3::Zero());
  auto reference =
      ComputeAbaVelocity(Transform::Identity(), Velocity::Zero(), B(0.0F), qd0);
  ASSERT_FALSE(achilles::util::AllTrue(reference.v.IsZero()))
      << "Test premise violated: qd0 produced zero velocity.";

  EXPECT_TRUE(Lane0Approx(
      view.Load<ABAField::kSpatialVelocity, B>(root_group), reference.v
  ));
  EXPECT_TRUE(Lane0Approx(
      view.Load<ABAField::kSpatialVelocity, B>(child_group), reference.v
  ));
}

// From rest under a constant acceleration a, one tick of semi-implicit
// Euler moves the joint a dt^2 (velocity first, then position from the new
// velocity), while RK4 moves it exactly a dt^2 / 2 -- so the angle after
// one Step says which integrator ran. For this joint a = tau / Izz = 1.
constexpr float kOneTickDt = 0.5F;
constexpr float kEulerOneTickAngle = kOneTickDt * kOneTickDt;
constexpr float kExactOneTickAngle = 0.5F * kOneTickDt * kOneTickDt;

// Without SetIntegrator, Step is semi-implicit Euler -- library callers get
// the original behavior unless they ask for something else.
TEST(Simulation, DefaultIntegratorIsSemiImplicitEuler) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  Yaw(sim).Apply(4.0F);

  sim.Step(kOneTickDt);

  EXPECT_NEAR(JointAngleZ(sim), kEulerOneTickAngle, 1e-6F);
}

// SetIntegrator before Init must survive Init -- Init rebuilds the sim's
// state, and the selection mustn't be part of what it throws away.
TEST(Simulation, SetIntegratorBeforeInitIsUsedByStep) {
  TempDir dir;
  std::filesystem::path file = WriteRevoluteZWithYaw(dir, 0.0F);
  Simulation sim;
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  sim.LoadArowFile(file.string());
  sim.Init();
  Yaw(sim).Apply(4.0F);

  sim.Step(kOneTickDt);

  EXPECT_NEAR(JointAngleZ(sim), kExactOneTickAngle, 1e-6F);
}

// SetIntegrator after Init (between Steps) takes effect on the next Step.
TEST(Simulation, SetIntegratorAfterInitTakesEffectOnTheNextStep) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  Yaw(sim).Apply(4.0F);

  sim.Step(kOneTickDt);

  EXPECT_NEAR(JointAngleZ(sim), kExactOneTickAngle, 1e-6F);
}

// Init runs algorithms::Setup (mj_setConst) once, before any Step: the
// contact solver's inverse weights exist straight after Init. The joint's
// Izz = 4 on a fixed base, so dof_invweight0 = 1 / 4 and body_invweight0's
// rotational mean is (1 / 4) / 3.
TEST(Simulation, InitRunsTheSetupListBeforeAnyStep) {
  using achilles::algorithms::contact_solver::ContactSolverAlgorithm;
  using achilles::algorithms::contact_solver::ContactSolverField;
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.3F);

  auto view = sim.Context().ViewFor<ContactSolverAlgorithm>();
  EXPECT_NEAR(
      (view.Load<ContactSolverField::kDofInvWeight, float>(0)[0]), 0.25F, 1e-6F
  );
  EXPECT_NEAR(
      (view.Load<ContactSolverField::kInvWeight, float>(0)(1, 0)),
      0.25F / 3.0F,
      1e-6F
  );
}

// End to end from an .arow file: a constant torque (re-applied every tick)
// spins a joint up without bound (qdd = tau / Izz), but a joint_range_upper
// of 0.5 stops it there, through Simulation::Step's default tick.
TEST(Simulation, JointLimitFromArowStopsTheJoint) {
  TempDir dir;
  std::filesystem::path file = WriteRevoluteZWithYaw(
      dir,
      0.0F,
      0.0F,
      "      joint_limited: [1]\n"
      "      joint_range_lower: [-0.5, 0,0,0,0,0]\n"
      "      joint_range_upper: [0.5, 0,0,0,0,0]\n"
      "      joint_limit_margin: [0]\n"
  );
  Simulation sim;
  sim.LoadArowFile(file.string());
  sim.Init();

  AngularActuator actuator = Yaw(sim);
  for (int tick = 0; tick < 1000; ++tick) {
    actuator.Apply(4.0F);
    sim.Step(0.002F);
  }

  EXPECT_NEAR(JointAngleZ(sim), 0.5F, 0.01F);
}

namespace {

// qdd of the single real joint -- tau / Izz, with Izz = 4 (SimpleInertia).
float JointAccelerationZ(Simulation& sim) {
  return sim.Context()
      .ViewFor<ABAAlgorithm>()
      .Load<ABAField::kJointAcceleration, float>(0)[0];
}

}  // namespace

// The end-to-end contract: an effort Apply()ed before Step drives that
// Step, at qdd = tau / Izz.
TEST(SimulationActuator, EffortDrivesTheNextStep) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  Yaw(sim).Apply(5.0F);
  sim.Step(0.0F);
  EXPECT_FLOAT_EQ(JointAccelerationZ(sim), 5.0F / 4.0F);
}

// Effort is per tick: a Step with nothing Apply()ed sees none of the last
// tick's.
TEST(SimulationActuator, EffortLastsExactlyOneStep) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  AngularActuator actuator = Yaw(sim);
  actuator.Apply(4.0F);
  sim.Step(0.0F);
  EXPECT_FLOAT_EQ(JointAccelerationZ(sim), 1.0F);
  sim.Step(0.0F);
  EXPECT_FLOAT_EQ(JointAccelerationZ(sim), 0.0F);
}

// RK4 evaluates ABA four times per tick; every evaluation must see the
// same effort (the swap is per Step, not per ABAStep), so the joint moves
// exactly as far as under a constant torque.
TEST(SimulationActuator, EveryAbaEvaluationInATickSeesTheSameEffort) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  sim.SetIntegrator(Simulation::Integrator::kRungeKutta4);
  Yaw(sim).Apply(4.0F);
  sim.Step(kOneTickDt);
  EXPECT_NEAR(JointAngleZ(sim), kExactOneTickAngle, 1e-6F);
}

// Finding one needs the built sim (its layout and its torque buffers), so
// doing it first is a catchable error, like ViewFor's.
TEST(SimulationActuator, ActuatorThrowsBeforeInit) {
  Simulation sim;
  EXPECT_THROW(Yaw(sim), std::runtime_error);
}

// Bad user input -- an unknown name, or asking for the wrong kind -- surfaces
// as std::invalid_argument through Simulation.
TEST(SimulationActuator, ActuatorThrowsOnBadInput) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  EXPECT_THROW(
      (void)sim.Actuator<achilles::interface::truth::Torque>("nope"),
      std::invalid_argument
  );
  EXPECT_THROW(
      (void)sim.Actuator<achilles::interface::truth::Force>("yaw"),
      std::invalid_argument
  );
}

// ---------------------------------------------------------------------------
// Sim time
// ---------------------------------------------------------------------------

// A caller pacing the sim against other clocks (a hardware emulator, a
// logger) needs sim time from the sim itself rather than its own tally.
TEST(SimulationClock, TimeSumsStepsAndInitResetsIt) {
  TempDir dir;
  Simulation sim = MakeInitializedSim(dir, 0.0F);
  EXPECT_EQ(sim.Time(), 0.0);
  for (int i = 0; i < 3; ++i) {
    sim.Step(0.01F);
  }
  EXPECT_NEAR(sim.Time(), 0.03, 1e-6);
  EXPECT_EQ(sim.StepCount(), 3U);
  sim.Init();
  EXPECT_EQ(sim.Time(), 0.0);
  EXPECT_EQ(sim.StepCount(), 0U);
}

// A failed step (here: before Init) doesn't move the clock.
TEST(SimulationClock, FailedStepLeavesTimeAlone) {
  Simulation sim;
  EXPECT_THROW(sim.Step(0.01F), std::runtime_error);
  EXPECT_EQ(sim.Time(), 0.0);
}

// ---------------------------------------------------------------------------
// Finding sensors and actuators
// ---------------------------------------------------------------------------

// A wrong name or instance throws, not a handle on someone else's row.
TEST(SimulationLookup, SensorRejectsAnUnknownNameOrInstance) {
  TempDir dir;
  scene::WriteArms(dir);
  Simulation sim;
  scene::LoadArms(dir, sim);
  using achilles::domain::sensing::Gyroscope;
  EXPECT_THROW((void)sim.Sensor<Gyroscope>("nope"), std::invalid_argument);
  EXPECT_THROW(
      (void)sim.Sensor<Gyroscope>("gyro", scene::kArmCopies),
      std::invalid_argument
  );
}

// Asking for a sensor as the wrong kind would read its records wrong.
TEST(SimulationLookup, SensorRejectsTheWrongKind) {
  TempDir dir;
  scene::WriteArms(dir);
  Simulation sim;
  scene::LoadArms(dir, sim);
  EXPECT_THROW(
      (void)sim.Sensor<achilles::domain::sensing::Encoder>("gyro"),
      std::invalid_argument
  );
}

// Asking for an actuator as the wrong kind would write its records wrong.
TEST(SimulationLookup, ActuatorRejectsTheWrongKind) {
  TempDir dir;
  Simulation sim;
  scene::LoadShaft(dir, sim, "angular", "");
  EXPECT_THROW(
      (void)sim.Actuator<achilles::domain::actuation::DcMotor>("shaft_motor"),
      std::invalid_argument
  );
}

// No handle exists before the sim does.
TEST(SimulationLookup, SensorThrowsBeforeInit) {
  Simulation sim;
  EXPECT_THROW(
      (void)sim.Sensor<achilles::domain::sensing::Gyroscope>("gyro"),
      std::runtime_error
  );
}

// ---------------------------------------------------------------------------
// Bad attachment files
// ---------------------------------------------------------------------------

// The seed a run used can be read back to reproduce it.
TEST(SimulationAttachmentFiles, InitRemembersItsSeed) {
  TempDir dir;
  scene::WriteArms(dir);
  Simulation seeded;
  scene::LoadArms(dir, seeded, 42);
  EXPECT_EQ(seeded.Seed(), 42U);
}

// A misspelled setting would otherwise silently do nothing.
TEST(SimulationAttachmentFiles, AnUnknownSensorSettingFailsInit) {
  TempDir dir;
  scene::WriteArms(dir, {"perod: 0.1"});
  Simulation sim;
  EXPECT_THROW(scene::LoadArms(dir, sim), std::invalid_argument);
}

// A misspelled setting fails loudly instead of doing nothing.
TEST(SimulationAttachmentFiles, AnUnknownActuatorSettingFailsInit) {
  TempDir dir;
  Simulation sim;
  EXPECT_THROW(
      scene::LoadShaft(
          dir, sim, "dc_motor", scene::kShaftMotor + "  nope: 1\n"
      ),
      std::invalid_argument
  );
}

// A kind no one registered can't be configured.
TEST(SimulationAttachmentFiles, AnUnknownKindFailsInit) {
  TempDir dir;
  dir.Write(
      "odd.arow", scene::SensorFile("odd", "no_such_kind", "arm", "link")
  );
  scene::WriteArms(dir, {}, {"odd.arow"});
  Simulation sim;
  EXPECT_THROW(scene::LoadArms(dir, sim), std::invalid_argument);
}

// Names find handles, so two of one name are refused.
TEST(SimulationAttachmentFiles, TwoSensorsWithOneNameFailToLoad) {
  TempDir dir;
  dir.Write("twin.arow", scene::SensorFile("gyro", "gyroscope", "arm", "link"));
  scene::WriteArms(dir, {}, {"twin.arow"});
  Simulation sim;
  EXPECT_THROW(
      sim.LoadArowFile((dir.Path() / "world.arow").string()),
      achilles::interface::ArchetypeLoadError
  );
}

// A sensor mounted on a joint that doesn't exist is refused.
TEST(SimulationAttachmentFiles, ASensorOnAnUnknownJointFails) {
  TempDir dir;
  dir.Write(
      "lost.arow", scene::SensorFile("lost", "gyroscope", "arm", "elbow")
  );
  scene::WriteArms(dir, {}, {"lost.arow"});
  Simulation sim;
  EXPECT_THROW(
      scene::LoadArms(dir, sim), achilles::interface::ArchetypeLoadError
  );
}

namespace {

// A planar pendulum link (unit mass, center 0.5 along its own x) on a
// revolute-z joint at `x` along its parent's x, at angle q0, as the
// fields: block of an .arow joint, indented `pad`.
std::string PendulumLinkFields(float x, float q0, const std::string& pad) {
  std::ostringstream out;
  out << pad << "joint_subspace: [0,0,0,0,0,0,0,0,0,0,0,0,1,"
      << "0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]\n"
      << pad << "joint_activation_mask: [1]\n"
      << pad << "fixed_joint_transform: [" << x << ",0,0, 1,0,0,0]\n"
      << pad << "rigid_body_inertia: [1, 0.5,0,0, 0.01,0.26,0.26, 0,0,0]\n"
      << pad << "joint_position: [0,0,0, " << std::cos(q0 * 0.5F) << ", 0,0, "
      << std::sin(q0 * 0.5F) << "]\n"
      << pad << "joint_velocity: [0.5, 0,0,0,0,0]\n";
  return out.str();
}

// joint_position's leaves for angle q0, as a per_copy entry.
std::string PendulumPosition(float q0) {
  std::ostringstream out;
  out << "[0,0,0, " << std::cos(q0 * 0.5F) << ", 0,0, " << std::sin(q0 * 0.5F)
      << "]";
  return out.str();
}

constexpr std::array<float, 3> kArmAngles = {0.3F, -0.7F, 1.1F};

float Qdd(
    Simulation& sim, const achilles::domain::layout::JointAddress& joint
) {
  namespace quantity = achilles::domain::attachment::quantity;
  return sim.State<const quantity::JointAcceleration>(joint).Read()[0];
}

}  // namespace

// Three arms hung off one hub as copies of one archetype (their angles per
// copy) step exactly like the same arms written as three sibling joints:
// the copies share a lane group whose lanes all read the hub, broadcast,
// and sum their reactions into it -- only the three real lanes, never the
// padding beside them.
TEST(SimulationCopies, CopiesOnOneJointStepLikeSiblingJoints) {
  TempDir dir;
  std::filesystem::path config = dir.Write(
      "config.yaml",
      "base_acceleration: {angular: [0,0,0], linear: [0,9.8,0]}\n"
  );
  std::string siblings =
      "archetype: scene\njoints:\n  - name: hub\n    fields:\n" +
      PendulumLinkFields(0.0F, 0.2F, "      ");
  for (std::size_t i = 0; i < kArmAngles.size(); ++i) {
    siblings += "  - name: arm" + std::to_string(i) +
                "\n    parent: hub\n    fields:\n" +
                PendulumLinkFields(1.0F, kArmAngles[i], "      ");
  }
  std::filesystem::path sibling_file = dir.Write("siblings.arow", siblings);

  std::string arm_fields = PendulumLinkFields(1.0F, 0.0F, "      ");
  arm_fields = arm_fields.substr(0, arm_fields.find("      joint_position"));
  dir.Write(
      "arm.arow",
      "archetype: arm\ncopies: 3\nattach: {archetype: scene, joint: hub}\n"
      "joints:\n  - name: body\n    fields:\n" +
          arm_fields + "      joint_position: {per_copy: [" +
          PendulumPosition(kArmAngles[0]) + ", " +
          PendulumPosition(kArmAngles[1]) + ", " +
          PendulumPosition(kArmAngles[2]) +
          "]}\n      joint_velocity: [0.5, 0,0,0,0,0]\n"
  );
  std::filesystem::path copy_file = dir.Write(
      "copies.arow",
      "archetype: scene\nincludes: [arm.arow]\njoints:\n  - name: hub\n"
      "    fields:\n" +
          PendulumLinkFields(0.0F, 0.2F, "      ")
  );

  Simulation as_siblings;
  as_siblings.LoadArowFile(sibling_file.string());
  as_siblings.LoadConfigFile(config.string());
  as_siblings.Init();
  Simulation as_copies;
  as_copies.LoadArowFile(copy_file.string());
  as_copies.LoadConfigFile(config.string());
  as_copies.Init();
  as_siblings.Step(0.001F);
  as_copies.Step(0.001F);

  EXPECT_NEAR(
      Qdd(as_copies, {"scene", "hub", 0}),
      Qdd(as_siblings, {"scene", "hub", 0}),
      1e-4F
  );
  for (std::size_t i = 0; i < kArmAngles.size(); ++i) {
    EXPECT_NEAR(
        Qdd(as_copies, {"arm", "body", i}),
        Qdd(as_siblings, {"scene", "arm" + std::to_string(i), 0}),
        1e-4F
    ) << "arm "
      << i;
  }
}
