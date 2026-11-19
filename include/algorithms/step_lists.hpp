// What runs: every tick list, the setup list, and the step lists inside them.
// Doc: docs/code/algorithms_step_lists.md

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <ratio>
#include <string_view>

#include "algorithms/aba/aba_step.hpp"
#include "algorithms/attachment/attachment_step.hpp"
#include "algorithms/broad_phase/broad_phase_step.hpp"
#include "algorithms/clock/clock_step.hpp"
#include "algorithms/contact_solver/contact_solver_step.hpp"
#include "algorithms/euler/euler_step.hpp"
#include "algorithms/joint_limit/joint_limit_step.hpp"
#include "algorithms/midpoint/midpoint_step.hpp"
#include "algorithms/narrow_phase/narrow_phase_step.hpp"
#include "algorithms/rk4/rk4_step.hpp"
#include "algorithms/verlet/verlet_step.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms {

// What the integrators run (step_lists.hpp): each tick's actuators and
// sensors, and the once-at-Init setup.
using Actuation = util::TypeList<attachment::DriveStep>;
using Sensing = util::TypeList<attachment::ReadStep>;
using AttachmentSetup = util::TypeList<attachment::InitStep>;

// MuJoCo's soft-constraint contact solver (engine_core_constraint.c,
// engine_solver.c), primal CG flavor (opt.solver = CG): the constrained
// joint acceleration qacc minimizing Gauss's principle plus each contact
// row's soft penalty,
//
//   1/2 (qacc - qacc_smooth)^T M (qacc - qacc_smooth)
//     + sum over active rows of 1/2 D (J qacc - aref)^2,  J qacc - aref < 0,
//
// where qacc_smooth is ABA's own unconstrained qdd. Solved after the
// collision pipeline and before Euler, as in mj_step: Euler then integrates the
// constrained qacc exactly the way it integrates any other.
//
// Contacts are pyramidal, condim 3: each of a pair's kSweptBoxContactSlots
// contacts is kPyramidEdges rows, J_edge = J_n +- mu J_t along the pair's
// two tangents (mju_makeFrame's), every row sharing its contact's distance,
// so its impedance and aref position term. A row is active while its
// contact is (kContactActive) and r = distance - margin < 0.
//
// Joint limits (algorithms/joint_limit) are rows in the same cost, one per
// DOF, mj_instantiateLimit's: J = side e_k on the joint's own DOF k, so
// J x is side x_k and J^T f is side f on that DOF alone -- every limit pass
// is a linear one, never a tree pass. A limit row is active while the
// detector says so (kLimitActive: limited, and r = distance - margin < 0),
// and its R is mj_makeImpedance's (1 - d) / d dof_invweight0.
//
// M is never formed. CG needs M x, M^-1 y, J x and J^T f, and each of those
// is an O(rows) pass over the tree reusing ABA's velocity-independent
// factors (x_up, I, U, D^-1): M x is RNEA at zero velocity, M^-1 y is ABA at
// zero velocity, J x and J^T f read a forward pass's body motion and feed a
// backward pass's body forces. The same M^-1 as MuJoCo's LDL solve, a
// different route to it.
//
// Fixed iteration counts, MJX-style: no early exit, so every tick runs the
// same passes and nothing branches on data. kContactSolverIterations CG
// iterations, each with kLineSearchIterations 1-D Newton steps on the
// exact (piecewise quadratic) cost along the search direction.
inline constexpr std::size_t kContactSolverIterations = 20;
inline constexpr std::size_t kLineSearchIterations = 4;

// One CG iteration (mj_solPrimal's loop body): the direction, the line
// search along it, and the step.
using ContactSolverIteration = util::ConcatT<
    util::TypeList<contact_solver::DirectionStep>,
    util::RepeatListT<
        util::TypeList<contact_solver::LineSearchStep>,
        kLineSearchIterations>,
    util::TypeList<contact_solver::UpdateStep>>;

// The whole solve, for a tick's step list: set up, take the warmstart (or
// not), kContactSolverIterations iterations, hand qacc back.
using ContactSolve = util::ConcatT<
    util::TypeList<contact_solver::SetupStep, contact_solver::UpdateStep>,
    util::RepeatListT<ContactSolverIteration, kContactSolverIterations>,
    util::TypeList<contact_solver::FinishStep>>;

// Integrators: each is the ordered list of Steps one tick runs (see
// engine::spec::StepLike). Every Step is a single pass of its own
// Algorithm's Ops; aba::ABAStep is the dynamics evaluation qdd = f(q, qd), and
// each integrator is just where it evaluates that and what it does with the
// result. ABA's fields are SharedAs-aliased with every integrator's, so
// each ABAStep reads whatever state the Step before it wrote. Every
// integrator starts with Effort: the actuators run on the tick's starting
// state, then aba::SwapTorqueStep hands ABA their torque, so a tick reads
// exactly what they make of the commands since the previous tick, however many
// times it evaluates ABA. Every integrator ends with clock::TickStep.
using Effort = util::ConcatT<Actuation, util::TypeList<aba::SwapTorqueStep>>;

// The collision pipeline: the broad phase's candidate pairs, then the
// narrow phase's contacts for them (algorithms/broad_phase,
// algorithms/narrow_phase), and every joint's limit rows
// (algorithms/joint_limit). The two phases read only the world pose ABA
// last wrote and the limit detector only q, so it runs anywhere after an
// ABAStep and sees that evaluation's pose.
using Collision = util::TypeList<
    broad_phase::BroadPhaseStep,
    narrow_phase::NarrowPhaseStep,
    joint_limit::JointLimitStep>;

// Sensing (Sensing, attachment/attachment_step.hpp) runs once per
// tick, where the tick's starting state (q_n, qd_n) is fully evaluated and, if
// the integrator has one, solved -- before anything integrates. Every
// sensor input then describes that one state: the state a caller sees
// between Step() calls.

// mj_step's order: ABA solves for the unconstrained qdd at (q, qd), the
// collision pipeline finds this pose's contacts, the contact solver
// (algorithms/contact_solver) replaces qdd with the constrained qacc, the
// sensors sample that solved state, Euler's kick integrates qacc into qd, and
// its position update integrates the updated qd into q for the next tick's ABA
// to read.
using SemiImplicitEuler = util::ConcatT<
    Effort,
    util::TypeList<aba::ABAStep>,
    Collision,
    ContactSolve,
    Sensing,
    util::TypeList<euler::VelocityStep, euler::PositionStep, clock::TickStep>>;

// See algorithms/verlet. Sensing follows the first ABA, at (q_n, qd_n).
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

// See algorithms/midpoint. Four fixed-point iterations per tick. Midpoint
// never evaluates ABA at (q_n, qd_n) itself -- its first evaluation is at
// the first trial, q_n advanced half a step at qd_n -- so sensing follows
// that one: its inputs lead the tick's starting state by up to dt/2.
inline constexpr std::size_t kImplicitMidpointIterations = 4;
using MidpointIteration =
    util::TypeList<midpoint::TrialStep, aba::ABAStep, midpoint::UpdateStep>;
using ImplicitMidpoint = util::ConcatT<
    Effort,
    util::TypeList<midpoint::BeginStep, midpoint::TrialStep, aba::ABAStep>,
    Sensing,
    util::TypeList<midpoint::UpdateStep>,
    util::RepeatListT<MidpointIteration, kImplicitMidpointIterations - 1>,
    util::TypeList<midpoint::CommitStep, clock::TickStep>>;

// See algorithms/rk4. Stage weights 1, 2, 2, 1; stages 2-4 advance from the
// tick's start by dt/2, dt/2, dt. Sensing follows stage 1, at (q_n, qd_n).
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

// See Integrator::kImplicitFast below.
using ImplicitFast = SemiImplicitEuler;

// What runs once, when a sim is built (interface::Simulation::Init), before
// its first tick -- MuJoCo's mj_setConst: ABA at the initial pose, then the
// contact solver's body_invweight0 from its factors, then every sensor's
// clock, locals and first reading, and every actuator's clock and state.
using Setup = util::ConcatT<
    util::TypeList<aba::ABAStep, contact_solver::InvWeightStep>,
    AttachmentSetup>;

}  // namespace achilles::algorithms
