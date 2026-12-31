// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What runs: every tick list, the setup list, and the step lists inside them.
// Doc: docs/code/algorithms_step_lists.md

#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <ratio>
#include <string_view>

#include "algorithms/aba/aba_step.hpp"
#include "algorithms/attachment/attachment_step.hpp"
#include "algorithms/broad_phase/broad_phase_step.hpp"
#include "algorithms/clock/clock_step.hpp"
#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/contact_solver/contact_solver_step.hpp"
#include "algorithms/euler/euler_step.hpp"
#include "algorithms/joint_limit/joint_limit_step.hpp"
#include "algorithms/midpoint/midpoint_step.hpp"
#include "algorithms/narrow_phase/narrow_phase_step.hpp"
#include "algorithms/rk4/rk4_step.hpp"
#include "algorithms/verlet/verlet_step.hpp"
#include "engine/context/sim_context.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms {

// Every actuator's tick.
using Actuation = util::TypeList<attachment::DriveStep>;
// Every sensor's tick: once, where the tick's starting state is evaluated and
// solved, before anything integrates, so every reading describes the state a
// caller sees between Step() calls.
using Sensing = util::TypeList<attachment::ReadStep>;
// Every attachment's setup, once at Init.
using AttachmentSetup = util::TypeList<attachment::InitStep>;

// The most iterations a solve runs: the solve stops sooner once converged.
inline constexpr std::size_t kContactSolverIterations = 20;
// 1-D Newton steps per iteration, on the exact piecewise-quadratic cost.
inline constexpr std::size_t kLineSearchIterations = 4;

// One iteration (mj_solPrimal's loop body): the direction, the line search
// along it, and Update's step, ending in the convergence test.
template <typename Update>
using ContactSolverIteration = util::ConcatT<
    util::TypeList<contact_solver::DirectionStep>,
    util::RepeatListT<
        util::TypeList<contact_solver::LineSearchStep>,
        kLineSearchIterations>,
    util::TypeList<Update>>;

// Every iteration after the first, stopping once converged: the flag is read
// between iterations, never inside a pass.
template <typename Update>
struct IterateUntilConvergedStep {
  using FieldEnum = contact_solver::ContactSolverField;

  // Iterates until kContinue reads zero or the cap is reached.
  //
  // SimStateT: the SimContext type.
  // Config: the whole-sim config type.
  // DtT: the timestep's type.
  // sim_state: the context every iteration runs over.
  // config: the sim's config, passed through to each iteration.
  // dt: the tick's length, in s, passed through to each iteration.
  // Example: IterateUntilConvergedStep<Update>::Step(sim_state, config, dt);
  template <
      engine::context::SimContextLike SimStateT,
      typename Config,
      std::floating_point DtT>
  static void Step(const SimStateT& sim_state, const Config& config, DtT dt) {
    sim_state.template StepWhile<
        ContactSolverIteration<Update>,
        contact_solver::ContactSolverAlgorithm,
        FieldEnum::kContinue,
        kContactSolverIterations - 1>(dt, config);
  }
};

// Every iteration: the first always runs, as in mj_solPrimal, whose test
// follows each iteration; the rest only until converged.
template <typename Update>
using ContactSolverIterations = util::ConcatT<
    ContactSolverIteration<Update>,
    util::TypeList<IterateUntilConvergedStep<Update>>>;

// MuJoCo's soft-constraint solver, primal: qacc minimizes Gauss's principle
// plus each active row's soft penalty, qacc_smooth being ABA's qdd. Contacts
// are pyramidal, condim 3; joint limits are rows in the same cost. M is never
// formed: M x, M^-1 y, J x and J^T f are tree passes over ABA's factors. Set
// up, take the warmstart or not, iterate, hand qacc back; after the collision
// pipeline and before the integrator, as in mj_step.
//
// The solvers differ only in their updates: FirstUpdate runs once, right after
// the warmstart, and Update ends every iteration.
template <typename FirstUpdate, typename Update>
using ContactSolveOf = util::ConcatT<
    util::TypeList<contact_solver::SetupStep, FirstUpdate>,
    ContactSolverIterations<Update>,
    util::TypeList<contact_solver::FinishStep>>;

// CG's solve.
using CgSolve =
    ContactSolveOf<contact_solver::UpdateStep, contact_solver::UpdateStep>;
// Newton's solve: its first update factors H, and the rest reuse the factors.
using NewtonSolve = ContactSolveOf<
    contact_solver::NewtonFactorStep,
    contact_solver::NewtonUpdateStep>;

// The default solver's solve.
using ContactSolve = CgSolve;

// Integrators are the Step lists one tick runs; ABA's fields are shared with
// every integrator's, so each ABAStep reads what the Step before it wrote.
// Each starts with Effort, the actuators on the tick's starting state, then
// SwapTorqueStep hands ABA their torque; each ends with clock::TickStep.
using Effort = util::ConcatT<Actuation, util::TypeList<aba::SwapTorqueStep>>;

// The collision pipeline: broad phase, narrow phase, joint limits. It reads
// only the pose ABA last wrote and q, so it runs anywhere after an ABAStep.
using Collision = util::TypeList<
    broad_phase::BroadPhaseStep,
    narrow_phase::NarrowPhaseStep,
    joint_limit::JointLimitStep>;

// Sensing (Sensing, attachment/attachment_step.hpp) runs once per
// tick, where the tick's starting state (q_n, qd_n) is fully evaluated and, if
// the integrator has one, solved -- before anything integrates. Every
// sensor input then describes that one state: the state a caller sees
// between Step() calls.

// mj_step's order: ABA at (q, qd), this pose's contacts, the contact solver's
// constrained qacc, sensing, then Euler's kick and position update. Solve is
// the contact solve's list (CgSolve or NewtonSolve).
template <typename Solve>
using SemiImplicitEulerWith = util::ConcatT<
    Effort,
    util::TypeList<aba::ABAStep>,
    Collision,
    Solve,
    Sensing,
    util::TypeList<euler::VelocityStep, euler::PositionStep, clock::TickStep>>;
// Semi-implicit Euler with the default contact solver.
using SemiImplicitEuler = SemiImplicitEulerWith<ContactSolve>;

// algorithms/verlet's tick. Sensing follows the first ABA, at (q_n, qd_n).
using VelocityVerlet = util::ConcatT<
    Effort,
    util::TypeList<aba::ABAStep>,
    Sensing,
    util::TypeList<
        verlet::KickStep<std::ratio<1, 2>>,
        verlet::DriftStep,
        aba::ABAStep,
        verlet::KickStep<std::ratio<1, 2>>,
        clock::TickStep>>;

// Fixed-point iterations per implicit-midpoint tick.
inline constexpr std::size_t kImplicitMidpointIterations = 4;
// One fixed-point iteration: the trial, ABA at it, the update.
using MidpointIteration =
    util::TypeList<midpoint::TrialStep, aba::ABAStep, midpoint::UpdateStep>;
// algorithms/midpoint's tick. It never evaluates ABA at (q_n, qd_n), so
// sensing follows the first trial, leading the starting state by up to dt/2.
using ImplicitMidpoint = util::ConcatT<
    Effort,
    util::TypeList<midpoint::BeginStep, midpoint::TrialStep, aba::ABAStep>,
    Sensing,
    util::TypeList<midpoint::UpdateStep>,
    util::RepeatListT<MidpointIteration, kImplicitMidpointIterations - 1>,
    util::TypeList<midpoint::CommitStep, clock::TickStep>>;

// algorithms/rk4's tick: weights 1, 2, 2, 1; stages 2-4 advance from the start
// by dt/2, dt/2, dt. Sensing follows stage 1, at (q_n, qd_n).
using RungeKutta4 = util::ConcatT<
    Effort,
    util::TypeList<rk4::BeginStep, aba::ABAStep>,
    Sensing,
    util::TypeList<
        rk4::AccumulateStep<std::ratio<1>>,
        rk4::AdvanceStep<std::ratio<1, 2>>,
        aba::ABAStep,
        rk4::AccumulateStep<std::ratio<2>>,
        rk4::AdvanceStep<std::ratio<1, 2>>,
        aba::ABAStep,
        rk4::AccumulateStep<std::ratio<2>>,
        rk4::AdvanceStep<std::ratio<1>>,
        aba::ABAStep,
        rk4::AccumulateStep<std::ratio<1>>,
        rk4::CommitStep,
        clock::TickStep>>;

// Integrator::kImplicitFast's tick (interface/integrator.hpp): MuJoCo's
// implicitfast integrates velocity-dependent forces (joint damping, actuator
// and fluid forces) implicitly, and drops the Coriolis derivatives. The
// engine has no joint damping or fluid, and its actuators' velocity terms
// (a DC motor's back-EMF and friction) are computed explicitly, inside the
// actuator, from the tick's starting state. Nothing is left for D, so the
// scheme is semi-implicit Euler.
template <typename Solve>
using ImplicitFastWith = SemiImplicitEulerWith<Solve>;
// Implicit-fast with the default contact solver.
using ImplicitFast = ImplicitFastWith<ContactSolve>;

// What runs once at Simulation::Init, before the first tick (MuJoCo's
// mj_setConst): ABA at the initial pose, the contact solver's
// body_invweight0, then every attachment's setup.
using Setup = util::ConcatT<
    util::TypeList<aba::ABAStep, contact_solver::InvWeightStep>,
    AttachmentSetup>;

}  // namespace achilles::algorithms
