// VelocityStep::Step and PositionStep::Step wire IntegrateVelocityOp and
// IntegratePositionOp into a real EulerView via a real SimAllocator, the same
// way algorithms_aba_aba_step.cpp exercises ABAStep. Unlike ABA, Euler names no
// JointTopology of its own -- ForwardBatched is a LinearTraversal driven by
// view.Size() (see euler_step.hpp's header comment), so there's no parent/child
// relationship for these tests to set up. Every archetype below is therefore a
// flat set of independent, always-root, single-joint instances: what matters
// for Euler is how many rows exist and how they're batched into lane groups,
// not the tree shape.
//
// EulerFieldTraits still names TopologicalOrdering (shared with ABA, see
// euler_data.hpp) purely so a sim hosting both algorithms only needs one
// JointTopology; that's why MakeSim below still goes through the same
// Archetype/root_parents machinery algorithms_aba_aba_step.cpp's own MakeSim
// does, and why BatchGroup still resolves a joint to a lane group via the real
// Layout rather than assuming a row layout by hand.
//
// A View's batched Store/Store<F, MathematicalT> always writes one whole
// lane group at a time (see view.hpp's own comment on Load/Store), so two
// joints that land in the same lane group can't independently hold two
// different values through this API -- exactly the same constraint
// algorithms_aba_aba_step.cpp works within by only ever giving one real joint's
// data per group. The multi-group test below follows that same shape: it
// assigns one value per distinct lane GROUP (not per joint), so a joint's
// expected result only ever depends on which group it landed in.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <set>
#include <utility>
#include <vector>

#include "algorithms/euler/euler_data.hpp"
#include "algorithms/euler/euler_step.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "engine/allocation/sim_allocator.hpp"
#include "interface/sim_config.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/simd_ops.hpp"

using namespace achilles::algorithms;
using namespace achilles::algorithms::euler;
using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointRef;
using achilles::engine::allocation::SimAllocator;
using achilles::interface::SimConfig;
using achilles::policy::ordering::TopologicalOrdering;

namespace {

using B = MathematicalT;

std::size_t Lane() { return B::size; }

::testing::AssertionResult BatchTrue(const auto& mask) {
  if (achilles::util::AllTrue(mask)) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << "not all lanes true";
}

::testing::AssertionResult BatchApprox(const auto& lhs, const auto& rhs) {
  return BatchTrue(lhs.IsApprox(rhs));
}

// One archetype, `instance_count` independent single-joint instances, every
// one its own root (Euler never reads a parent, so there's no tree to build
// beyond satisfying TopologicalOrdering::Build's own single-root-per-
// instance precondition -- see TopologicalOrdering::SortTree).
SimAllocator<EulerAlgorithm> MakeSim(std::size_t instance_count) {
  std::vector<JointRef> root_parents(instance_count, JointRef{0, 0});
  std::array<Archetype, 1> archetypes = {Archetype(
      "joints",
      {achilles::domain::layout::kNoParent},
      std::move(root_parents),
      true,
      {}
  )};
  return SimAllocator<EulerAlgorithm>(
      achilles::domain::archetype::ArchetypeSet(archetypes)
  );
}

std::size_t BatchGroup(
    const achilles::domain::layout::JointLayout& layout, std::size_t instance
) {
  return layout.ToSorted(instance, 0) / Lane();
}

void PopulateVelocityJoint(
    EulerView& view,
    std::size_t group,
    const Acceleration& qdd,
    const Velocity& qd = Velocity::Zero()
) {
  view.Store<EulerField::kJointAcceleration, B>(group, qdd);
  view.Store<EulerField::kJointVelocity, B>(group, qd);
}

// Row 2 (yaw / angular-Z) driven by generalized-coordinate slot 0 -- a
// single-DOF revolute joint.
Matrix6x6 RevoluteZSubspace() {
  Matrix6x6 s = Matrix6x6::Zero();
  s(2, 0) = B(1.0F);
  return s;
}

// Row 3 (linear-X) driven by generalized-coordinate slot 0 -- a prismatic
// joint, used to prove the real View round-trips a Transform-typed
// kJointPosition's translation half correctly (not just its rotation
// half, which every other position test here exercises).
Matrix6x6 PrismaticXSubspace() {
  Matrix6x6 s = Matrix6x6::Zero();
  s(3, 0) = B(1.0F);
  return s;
}

void PopulatePositionJoint(
    EulerView& view,
    std::size_t group,
    const Matrix6x6& s,
    const Velocity& qd,
    const Transform& x_joint = Transform::Identity()
) {
  view.Store<EulerField::kJointSubspace, B>(group, s);
  view.Store<EulerField::kJointVelocity, B>(group, qd);
  view.Store<EulerField::kJointPosition, B>(group, x_joint);
}

}  // namespace

// A single real joint: after one Step, its velocity must equal qdd*dt
// (starting from zero), recomputed independently via Vector6's own scalar
// multiply rather than by calling Acceleration::Integrate again -- proves
// the full Step (real EulerView, real traversal, real OpInvoker) actually
// carries the acceleration field into the velocity field, not just that
// IntegrateVelocityOp::operator() does so in isolation
// (algorithms_euler_euler_ops.cpp).
TEST(EulerVelocityStep, SingleJointIntegratesConstantAcceleration) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Acceleration qdd(
      Vector3(B(1.0F), B(0.0F), B(0.0F)), Vector3(B(0.0F), B(0.0F), B(-2.0F))
  );
  PopulateVelocityJoint(view, group, qdd);

  SimConfig sim_config;
  VelocityStep::Step(sim.SimContext(), sim_config, 0.5F);

  Velocity expected(qdd.AsVector6() * B(0.5F));
  EXPECT_TRUE(
      BatchApprox(view.Load<EulerField::kJointVelocity, B>(group), expected)
  );
}

// Zero acceleration must leave a nonzero pre-existing velocity untouched --
// the Step-level counterpart to IntegrateVelocityOpTest.
// ZeroAccelerationLeavesVelocityUnchanged, here through the real traversal
// and View rather than a direct operator() call.
TEST(EulerVelocityStep, ZeroAccelerationLeavesVelocityAtInitialValue) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Velocity qd_initial(
      Vector3(B(0.1F), B(0.2F), B(0.3F)), Vector3(B(0.4F), B(0.5F), B(0.6F))
  );
  PopulateVelocityJoint(view, group, Acceleration::Zero(), qd_initial);

  SimConfig sim_config;
  VelocityStep::Step(sim.SimContext(), sim_config, 1.0F);

  EXPECT_TRUE(
      BatchApprox(view.Load<EulerField::kJointVelocity, B>(group), qd_initial)
  );
}

// IntegrateVelocityOp has no Initialize, so -- unlike ABA's articulated-
// inertia accumulator (see AbaStep.RepeatedStepsProduceConsistentResults)
// -- nothing resets kJointVelocity between Step() calls. That's the whole
// point of an integrator: repeated Step calls with the same constant
// acceleration must keep accumulating, so N steps of dt each must land on
// N*qdd*dt, not qdd*dt.
TEST(EulerVelocityStep, RepeatedStepsAccumulateVelocity) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Acceleration qdd(Vector3::Zero(), Vector3(B(0.0F), B(0.0F), B(-9.8F)));
  PopulateVelocityJoint(view, group, qdd);

  SimConfig sim_config;
  constexpr int kSteps = 3;
  constexpr float kDt = 0.1F;
  for (int i = 0; i < kSteps; ++i) {
    VelocityStep::Step(sim.SimContext(), sim_config, kDt);
  }

  Velocity expected(qdd.AsVector6() * B(kDt * static_cast<float>(kSteps)));
  EXPECT_TRUE(
      BatchApprox(view.Load<EulerField::kJointVelocity, B>(group), expected)
  );
}

// More than one lane group's worth of real joints: proves the
// LinearTraversal driving IntegrateVelocityOp actually walks every group
// view.Size()/Stride covers, not just group 0 -- the shape every other test
// in this file (a single real joint, always padded up to exactly one lane
// group) can't distinguish from a traversal that silently stopped after the
// first group.
TEST(EulerVelocityStep, MultipleJointsAcrossLaneGroupsIntegrateIndependently) {
  std::size_t lane = Lane();
  std::size_t instance_count = lane * 2;
  SimAllocator<EulerAlgorithm> sim = MakeSim(instance_count);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  const auto& layout = sim.LayoutFor<TopologicalOrdering>();

  std::set<std::size_t> groups;
  for (std::size_t i = 0; i < instance_count; ++i) {
    groups.insert(BatchGroup(layout, i));
  }
  ASSERT_GT(groups.size(), 1U)
      << "Test premise violated: fewer than two lane groups were "
         "populated, so this test can't distinguish per-group processing "
         "from a traversal that only ever touches group 0.";

  // One value per distinct GROUP (not per joint -- see this file's header
  // comment on why joints sharing a group must share a value).
  for (std::size_t group : groups) {
    auto scale = static_cast<float>(group + 1);
    Acceleration qdd(Vector3::Zero(), Vector3(B(scale), B(0.0F), B(0.0F)));
    Velocity qd0(Vector3::Zero(), Vector3(B(0.0F), B(scale * 0.1F), B(0.0F)));
    PopulateVelocityJoint(view, group, qdd, qd0);
  }

  SimConfig sim_config;
  VelocityStep::Step(sim.SimContext(), sim_config, 1.0F);

  for (std::size_t group : groups) {
    auto scale = static_cast<float>(group + 1);
    Acceleration qdd(Vector3::Zero(), Vector3(B(scale), B(0.0F), B(0.0F)));
    Velocity qd0(Vector3::Zero(), Vector3(B(0.0F), B(scale * 0.1F), B(0.0F)));
    Velocity expected = qd0 + Velocity(qdd.AsVector6() * B(1.0F));
    EXPECT_TRUE(
        BatchApprox(view.Load<EulerField::kJointVelocity, B>(group), expected)
    );
  }
}

// A single real joint, starting at Identity: after one Step, its pose
// must equal Exp(S*qd*dt) composed onto Identity -- recomputed
// independently via Transform::Exp/operator* (not by re-typing
// IntegratePositionOp's own expression) -- proving the full Step (real
// EulerView, real traversal, real OpInvoker) actually carries the velocity
// field into the position field, not just that IntegratePositionOp::
// operator() does so in isolation (algorithms_euler_euler_ops.cpp).
TEST(EulerPositionStep, SingleJointIntegratesConstantVelocity) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Matrix6x6 s = RevoluteZSubspace();
  Vector6 qd_coords(B(0.4F), B(0.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F));
  Velocity qd(qd_coords);
  PopulatePositionJoint(view, group, s, qd);

  SimConfig sim_config;
  PositionStep::Step(sim.SimContext(), sim_config, 0.5F);

  Velocity qd_spatial(s * qd_coords);
  Transform expected =
      Transform::Identity() * Transform::Exp(qd_spatial * B(0.5F));

  Transform actual = view.Load<EulerField::kJointPosition, B>(group);
  EXPECT_TRUE(BatchTrue(actual.Translation().IsApprox(expected.Translation())));
  EXPECT_TRUE(BatchTrue(actual.Rotation().IsApprox(expected.Rotation())));
}

// Zero velocity must leave a nonzero pre-existing pose untouched -- the
// Step-level counterpart to IntegratePositionOpTest.
// ZeroVelocityLeavesPositionUnchanged, here through the real traversal and
// View rather than a direct operator() call.
TEST(EulerPositionStep, ZeroVelocityLeavesPositionAtInitialValue) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Transform x_initial(
      Vector3(B(1.0F), B(2.0F), B(3.0F)), Quaternion::Identity()
  );
  PopulatePositionJoint(
      view, group, RevoluteZSubspace(), Velocity::Zero(), x_initial
  );

  SimConfig sim_config;
  PositionStep::Step(sim.SimContext(), sim_config, 1.0F);

  Transform actual = view.Load<EulerField::kJointPosition, B>(group);
  EXPECT_TRUE(BatchTrue(actual.Translation().IsApprox(x_initial.Translation()))
  );
  EXPECT_TRUE(BatchTrue(actual.Rotation().IsApprox(x_initial.Rotation())));
}

// IntegratePositionOp has no Initialize, so nothing resets kJointPosition
// between Step() calls -- repeated Step calls with the same constant
// velocity must keep composing onto the previous result (accumulating
// rotation about the same fixed axis, which stays exact -- a revolute
// joint's own one-parameter subgroup -- rather than resetting each time).
TEST(EulerPositionStep, RepeatedStepsComposeOntoPreviousPosition) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Matrix6x6 s = RevoluteZSubspace();
  Vector6 qd_coords(B(0.2F), B(0.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F));
  Velocity qd(qd_coords);
  PopulatePositionJoint(view, group, s, qd);

  SimConfig sim_config;
  constexpr int kSteps = 3;
  constexpr float kDt = 0.1F;
  for (int i = 0; i < kSteps; ++i) {
    PositionStep::Step(sim.SimContext(), sim_config, kDt);
  }

  Velocity qd_spatial(s * qd_coords);
  Transform expected = Transform::Exp(qd_spatial * B(kDt * 3.0F));

  Transform actual = view.Load<EulerField::kJointPosition, B>(group);
  EXPECT_TRUE(BatchTrue(actual.Translation().IsApprox(expected.Translation())));
  EXPECT_TRUE(BatchTrue(actual.Rotation().IsApprox(expected.Rotation())));
}

// A prismatic joint through the real Step/View path -- kJointPosition's
// TransformAssembler stores translation and rotation as separate leaves
// (see domain/archetype/archetype.hpp's comment on a Transform field's
// flattening order), so this proves the translation half round-trips through a
// real PlanarLayout block correctly, not just the rotation half every other
// test in this file exercises.
TEST(EulerPositionStep, PrismaticJointIntegratesTranslationThroughRealView) {
  SimAllocator<EulerAlgorithm> sim = MakeSim(1);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  std::size_t group = BatchGroup(sim.LayoutFor<TopologicalOrdering>(), 0);

  Matrix6x6 s = PrismaticXSubspace();
  Vector6 qd_coords(B(2.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F));
  PopulatePositionJoint(view, group, s, Velocity(qd_coords));

  SimConfig sim_config;
  PositionStep::Step(sim.SimContext(), sim_config, 0.5F);

  Transform actual = view.Load<EulerField::kJointPosition, B>(group);
  EXPECT_TRUE(BatchTrue(
      actual.Translation().IsApprox(Vector3(B(1.0F), B(0.0F), B(0.0F)))
  ));
  EXPECT_TRUE(BatchTrue(actual.Rotation().IsApprox(Quaternion::Identity())));
}

// More than one lane group's worth of real joints: proves the
// LinearTraversal driving IntegratePositionOp actually walks every group
// view.Size()/Stride covers, not just group 0.
TEST(EulerPositionStep, MultipleJointsAcrossLaneGroupsIntegrateIndependently) {
  std::size_t lane = Lane();
  std::size_t instance_count = lane * 2;
  SimAllocator<EulerAlgorithm> sim = MakeSim(instance_count);
  EulerView view = sim.ViewFor<EulerAlgorithm>();
  const auto& layout = sim.LayoutFor<TopologicalOrdering>();

  std::set<std::size_t> groups;
  for (std::size_t i = 0; i < instance_count; ++i) {
    groups.insert(BatchGroup(layout, i));
  }
  ASSERT_GT(groups.size(), 1U)
      << "Test premise violated: fewer than two lane groups were "
         "populated, so this test can't distinguish per-group processing "
         "from a traversal that only ever touches group 0.";

  Matrix6x6 s = RevoluteZSubspace();
  for (std::size_t group : groups) {
    auto scale = static_cast<float>(group + 1);
    Vector6 qd_coords(
        B(scale * 0.1F), B(0.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F)
    );
    PopulatePositionJoint(view, group, s, Velocity(qd_coords));
  }

  SimConfig sim_config;
  PositionStep::Step(sim.SimContext(), sim_config, 1.0F);

  for (std::size_t group : groups) {
    auto scale = static_cast<float>(group + 1);
    Vector6 qd_coords(
        B(scale * 0.1F), B(0.0F), B(0.0F), B(0.0F), B(0.0F), B(0.0F)
    );
    Velocity qd_spatial(s * qd_coords);
    Transform expected = Transform::Exp(qd_spatial * B(1.0F));

    Transform actual = view.Load<EulerField::kJointPosition, B>(group);
    EXPECT_TRUE(BatchTrue(actual.Translation().IsApprox(expected.Translation()))
    );
    EXPECT_TRUE(BatchTrue(actual.Rotation().IsApprox(expected.Rotation())));
  }
}
