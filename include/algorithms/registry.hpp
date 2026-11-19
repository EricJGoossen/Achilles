// Every algorithm the sim hosts: what memory exists, not what runs.

#pragma once

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/clock/clock_data.hpp"
#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/euler/euler_data.hpp"
#include "algorithms/joint_limit/joint_limit_data.hpp"
#include "algorithms/midpoint/midpoint_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "algorithms/rk4/rk4_data.hpp"
#include "algorithms/verlet/verlet_data.hpp"
#include "engine/context/sim_context.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms {

// Every physics Algorithm the engine hosts, registered once here --
// everything but the attachments, which read them. registry.hpp appends those
// to make RegisteredAlgorithms, the list SimAllocator carves -- so nothing
// else ever has to restate this pack. Adding a new physics algorithm to the
// sim is one line here.
//
// Hosting is not stepping: this list says what memory exists, and the
// integrator lists in step_lists.hpp say what one tick runs
// (SimContext::Step<List>).
// Every integrator is hosted side by side -- each one's fields are
// SharedAs-aliased onto ABA's own q/qd/qdd (see shared_slots.hpp), plus
// whatever private per-tick scratch it needs -- so switching integrators at
// runtime is just stepping a different list over the same state.
//
// ABA is first because the first Algorithm naming a SharedAs tag owns that
// block (SimAllocator::Carve).
//
// broad_phase::BroadPhaseAlgorithm comes before
// narrow_phase::NarrowPhaseAlgorithm for the same reason: the narrow phase
// only reads what the broad phase owns (its shape, world shape pose and
// candidate bitmask, via their SharedAs slots). When each runs in a tick is
// the integrator lists' business (step_lists.hpp).
using PhysicsAlgorithms = util::TypeList<
    aba::ABAAlgorithm,
    euler::EulerAlgorithm,
    broad_phase::BroadPhaseAlgorithm,
    narrow_phase::NarrowPhaseAlgorithm,
    joint_limit::JointLimitAlgorithm,
    contact_solver::ContactSolverAlgorithm,
    verlet::VerletAlgorithm,
    midpoint::MidpointAlgorithm,
    rk4::RK4Algorithm,
    clock::ClockAlgorithm>;

// Every algorithm the engine hosts: the physics, then the attachments, which
// name the physics' shared slots for their inputs, so the physics must own
// them first (the first algorithm naming a slot owns it).
using RegisteredAlgorithms = util::
    ConcatT<PhysicsAlgorithms, util::TypeList<attachment::AttachmentAlgorithm>>;

// The SimContext every hosted Algorithm lives in, and the shape of one
// integrator tick over it.
using RegisteredSimContext =
    engine::context::SimContextForT<RegisteredAlgorithms>;

}  // namespace achilles::algorithms
