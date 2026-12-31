// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The contact solver's stages, run as step lists.
// Doc: docs/code/algorithms_contact_solver_contact_solver_step.md

#pragma once

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/contact_solver/contact_solver_ops.hpp"
#include "algorithms/row_sets/collision_pairs.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"
#include "engine/algorithm.hpp"
#include "engine/context/sim_context.hpp"
#include "engine/op_invoker/algorithm_step.hpp"
#include "engine/spec/step_contract.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "policy/scan/pair_scan.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/gated_pair_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::contact_solver {

// Root to leaves, one lane group at a time.
using ForwardBatched = policy::traversal::
    TreeTraversal<policy::traversal::Direction::kForward, kLanes>;
// Leaves to root, one lane group at a time.
using BackwardBatched = policy::traversal::
    TreeTraversal<policy::traversal::Direction::kBackward, kLanes>;
// Every row, forward, kLanes at a time.
using LinearBatched = policy::traversal::
    LinearTraversal<policy::traversal::Direction::kForward, kLanes>;
// Every lane group of pairs with a contact this tick (kContactActive). Skipping
// the rest changes nothing: a row with no contact has D = 0 and a zero residual
// (SetupRowsOp), so it adds nothing to a sum, and a skipped group's per-pair
// values are read only by these passes, which skip it too.
using PairBatched = policy::traversal::
    GatedPairTraversal<policy::traversal::Direction::kForward, kLanes>;
// Once, over the solver's sim-wide scalars.
using Global = policy::traversal::GlobalTraversal;

// Every solver Step: one op_invoker::Step over the ContactSolverView, the
// TopologicalOrdering topology (body passes) and CollisionPairs' (pair
// passes, gated on kContactActive), running whatever Ops Derived::MakeOps
// returns. How often each stage runs is the tick's list (step_lists.hpp), never
// a loop in here.
// Example: struct FinishStep : SolverStep<FinishStep> { /* MakeOps */ };
template <typename Derived>
struct SolverStep {
  using FieldEnum = ContactSolverField;

  // Runs Derived's Ops.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // sim_config: the sim's config.
  // dt: the tick's length, in s.
  // Example: SetupStep::Step(sim_state, config, dt);
  template <engine::context::SimContextLike SimStateT>
  static void Step(
      const SimStateT& sim_state, const auto& sim_config, ScalarOperationT dt
  ) {
    const auto view = sim_state.template ViewFor<ContactSolverView>();
    const ContactSolverTopology& topology =
        sim_state.template TopologyFor<policy::ordering::TopologicalOrdering>();
    const domain::topology::PairTopology& pairs =
        sim_state.template TopologyFor<row_sets::CollisionPairs>();
    engine::op_invoker::Step(
        Derived::MakeOps(sim_config, dt),
        view,
        topology,
        pairs,
        policy::scan::MakePairGate<ContactSolverField::kContactActive>(view)
    );
  }
};

using engine::op_invoker::OpWalk;

// Once per sim, after ABA at the initial pose (mj_setConst's setInertia0):
// every body's inverse inertia, body_invweight0 and dof_invweight0, then
// trace(M), which the tolerance is relative to.
// Example: InvWeightStep::Step(sim_state, config, dt);
struct InvWeightStep : SolverStep<InvWeightStep> {
  // The stage's passes.
  //
  // Returns: Ops holding every setup-once pass.
  // Example: auto ops = InvWeightStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    return engine::op_invoker::Ops<
        OpWalk<ComputeInverseInertiaOp, ForwardBatched>,
        OpWalk<SeedCompositeInertiaOp, LinearBatched>,
        OpWalk<CompositeInertiaOp, BackwardBatched>>{
        ComputeInverseInertiaOp{},
        SeedCompositeInertiaOp{},
        CompositeInertiaOp{},
    };
  }
};

// Starts a tick's solve, after the collision pipeline: qacc = qacc_smooth,
// every contact and limit row's aref, D and residual, and the warmstart
// choice: the cost at last tick's qacc against the cost at qacc_smooth, along
// search = qacc_warm - qacc_smooth, for the following UpdateStep to step to.
// Example: SetupStep::Step(sim_state, config, dt);
struct SetupStep : SolverStep<SetupStep> {
  // The stage's passes.
  //
  // dt: the tick's length, in s.
  // Returns: Ops holding every setup pass.
  // Example: auto ops = SetupStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT dt) {
    return engine::op_invoker::Ops<
        OpWalk<BeginSolveOp, LinearBatched>,
        OpWalk<
            ApplyInertiaForwardOp<ContactSolverField::kQaccSmooth>,
            ForwardBatched>,
        OpWalk<SetupRowsOp, PairBatched>,
        OpWalk<SetupLimitRowsOp, LinearBatched>,
        OpWalk<
            ApplyInertiaForwardOp<ContactSolverField::kSearch>,
            ForwardBatched>,
        OpWalk<ApplyInertiaBackwardOp, BackwardBatched>,
        OpWalk<ProjectSearchOp, PairBatched>,
        OpWalk<ProjectLimitSearchOp, LinearBatched>,
        OpWalk<GaussTermsOp, LinearBatched>,
        OpWalk<WarmstartCostOp, PairBatched>,
        OpWalk<WarmstartLimitCostOp, LinearBatched>,
        OpWalk<ChooseWarmstartOp, Global>>{
        BeginSolveOp{},
        ApplyInertiaForwardOp<ContactSolverField::kQaccSmooth>{},
        SetupRowsOp(dt),
        SetupLimitRowsOp(dt),
        ApplyInertiaForwardOp<ContactSolverField::kSearch>{},
        ApplyInertiaBackwardOp{},
        ProjectSearchOp{},
        ProjectLimitSearchOp{},
        GaussTermsOp{},
        WarmstartCostOp{},
        WarmstartLimitCostOp{},
        ChooseWarmstartOp{},
    };
  }
};

// The search direction's M search and J search, and the Gauss half of the
// line search's quadratic, then a fresh line search from alpha = 0.
// Example: DirectionStep::Step(sim_state, config, dt);
struct DirectionStep : SolverStep<DirectionStep> {
  // The stage's passes.
  //
  // Returns: Ops holding every direction pass.
  // Example: auto ops = DirectionStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    return engine::op_invoker::Ops<
        OpWalk<
            ApplyInertiaForwardOp<ContactSolverField::kSearch>,
            ForwardBatched>,
        OpWalk<ApplyInertiaBackwardOp, BackwardBatched>,
        OpWalk<ProjectSearchOp, PairBatched>,
        OpWalk<ProjectLimitSearchOp, LinearBatched>,
        OpWalk<GaussTermsOp, LinearBatched>,
        OpWalk<BeginLineSearchOp, Global>>{
        ApplyInertiaForwardOp<ContactSolverField::kSearch>{},
        ApplyInertiaBackwardOp{},
        ProjectSearchOp{},
        ProjectLimitSearchOp{},
        GaussTermsOp{},
        BeginLineSearchOp{},
    };
  }
};

// One Newton step of the line search: the rows' slope and curvature at the
// current alpha, then alpha's update.
// Example: LineSearchStep::Step(sim_state, config, dt);
struct LineSearchStep : SolverStep<LineSearchStep> {
  // The stage's passes.
  //
  // Returns: Ops holding the line-search passes.
  // Example: auto ops = LineSearchStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    return engine::op_invoker::Ops<
        OpWalk<LineSearchRowsOp, PairBatched>,
        OpWalk<LineSearchLimitsOp, LinearBatched>,
        OpWalk<NewtonStepOp, Global>>{
        LineSearchRowsOp{}, LineSearchLimitsOp{}, NewtonStepOp{}
    };
  }
};

// CG's update: steps qacc, and every body's acceleration, to alpha, then what
// the next direction needs: each row's force and J^T f, the gradient, M^-1 of
// it, and the conjugate direction (steepest descent right after SetupStep).
// Last, whether another iteration would still improve enough.
// Example: UpdateStep::Step(sim_state, config, dt);
struct UpdateStep : SolverStep<UpdateStep> {
  // The stage's passes.
  //
  // sim_config: the tolerance the solve stops below.
  // Returns: Ops holding every update pass.
  // Example: auto ops = UpdateStep::MakeOps(config, dt);
  static auto MakeOps(
      const ContactSolverConfig& sim_config, ScalarOperationT /*dt*/
  ) {
    return engine::op_invoker::Ops<
        OpWalk<StepJointOp, LinearBatched>,
        OpWalk<StepBodyAccelerationOp, LinearBatched>,
        OpWalk<ContactForceOp, PairBatched>,
        OpWalk<ConstraintForceOp, BackwardBatched>,
        OpWalk<LimitForceOp, LinearBatched>,
        OpWalk<GradientOp, LinearBatched>,
        OpWalk<InverseInertiaBackwardOp<>, BackwardBatched>,
        OpWalk<InverseInertiaForwardOp<>, ForwardBatched>,
        OpWalk<ConjugacyTermsOp, LinearBatched>,
        OpWalk<ConjugateOp, Global>,
        OpWalk<UpdateSearchOp, LinearBatched>,
        OpWalk<ConvergedOp, Global>>{
        StepJointOp{},
        StepBodyAccelerationOp{},
        ContactForceOp{},
        ConstraintForceOp{},
        LimitForceOp{},
        GradientOp{},
        InverseInertiaBackwardOp<>{},
        InverseInertiaForwardOp<>{},
        ConjugacyTermsOp{},
        ConjugateOp{},
        UpdateSearchOp{},
        ConvergedOp(sim_config.contact_solver.tolerance),
    };
  }
};

// H^-1 grad's two passes: M^-1 grad's, over Newton's factors.
using HessianBackwardOp = InverseInertiaBackwardOp<
    ContactSolverField::kHessianU,
    ContactSolverField::kHessianDInv>;
using HessianForwardOp = InverseInertiaForwardOp<
    ContactSolverField::kHessianU,
    ContactSolverField::kHessianDInv>;

// Newton's first update, right after the warmstart: UpdateStep's step to alpha
// and its gradient, H factored at the qacc just reached (each body's active
// contact stiffness, then FactorHessianOp's backward pass), search =
// -H^-1 grad, and the same convergence test.
// Example: NewtonFactorStep::Step(sim_state, config, dt);
struct NewtonFactorStep : SolverStep<NewtonFactorStep> {
  // The stage's passes.
  //
  // sim_config: the tolerance the solve stops below.
  // Returns: Ops holding every update and factoring pass.
  // Example: auto ops = NewtonFactorStep::MakeOps(config, dt);
  static auto MakeOps(
      const ContactSolverConfig& sim_config, ScalarOperationT /*dt*/
  ) {
    return engine::op_invoker::Ops<
        OpWalk<StepJointOp, LinearBatched>,
        OpWalk<StepBodyAccelerationOp, LinearBatched>,
        OpWalk<ClearHessianOp, LinearBatched>,
        OpWalk<ContactForceOp, PairBatched>,
        OpWalk<ContactStiffnessOp, PairBatched>,
        OpWalk<ConstraintForceOp, BackwardBatched>,
        OpWalk<LimitForceOp, LinearBatched>,
        OpWalk<GradientOp, LinearBatched>,
        OpWalk<FactorHessianOp, BackwardBatched>,
        OpWalk<HessianBackwardOp, BackwardBatched>,
        OpWalk<HessianForwardOp, ForwardBatched>,
        OpWalk<NewtonSearchOp, LinearBatched>,
        OpWalk<ConvergedOp, Global>>{
        StepJointOp{},
        StepBodyAccelerationOp{},
        ClearHessianOp{},
        ContactForceOp{},
        ContactStiffnessOp{},
        ConstraintForceOp{},
        LimitForceOp{},
        GradientOp{},
        FactorHessianOp{},
        HessianBackwardOp{},
        HessianForwardOp{},
        NewtonSearchOp{},
        ConvergedOp(sim_config.contact_solver.tolerance),
    };
  }
};

// Newton's update in every later iteration: NewtonFactorStep's, reusing the
// factors it left.
// Example: NewtonUpdateStep::Step(sim_state, config, dt);
struct NewtonUpdateStep : SolverStep<NewtonUpdateStep> {
  // The stage's passes.
  //
  // sim_config: the tolerance the solve stops below.
  // Returns: Ops holding every update pass.
  // Example: auto ops = NewtonUpdateStep::MakeOps(config, dt);
  static auto MakeOps(
      const ContactSolverConfig& sim_config, ScalarOperationT /*dt*/
  ) {
    return engine::op_invoker::Ops<
        OpWalk<StepJointOp, LinearBatched>,
        OpWalk<StepBodyAccelerationOp, LinearBatched>,
        OpWalk<ContactForceOp, PairBatched>,
        OpWalk<ConstraintForceOp, BackwardBatched>,
        OpWalk<LimitForceOp, LinearBatched>,
        OpWalk<GradientOp, LinearBatched>,
        OpWalk<HessianBackwardOp, BackwardBatched>,
        OpWalk<HessianForwardOp, ForwardBatched>,
        OpWalk<NewtonSearchOp, LinearBatched>,
        OpWalk<ConvergedOp, Global>>{
        StepJointOp{},
        StepBodyAccelerationOp{},
        ContactForceOp{},
        ConstraintForceOp{},
        LimitForceOp{},
        GradientOp{},
        HessianBackwardOp{},
        HessianForwardOp{},
        NewtonSearchOp{},
        ConvergedOp(sim_config.contact_solver.tolerance),
    };
  }
};

// Hands the constrained qacc back to ABA's qdd.
// Example: FinishStep::Step(sim_state, config, dt);
struct FinishStep : SolverStep<FinishStep> {
  // The stage's passes.
  //
  // Returns: Ops holding FinishSolveOp.
  // Example: auto ops = FinishStep::MakeOps(config, dt);
  static auto MakeOps(const auto& /*sim_config*/, ScalarOperationT /*dt*/) {
    return engine::op_invoker::Ops<OpWalk<FinishSolveOp, LinearBatched>>{
        FinishSolveOp{}
    };
  }
};

}  // namespace achilles::algorithms::contact_solver
