// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// Every Algorithm the engine hosts, listed once. Hosting is not stepping: this
// says what memory exists; step_lists.hpp says what a tick runs. Every
// integrator is hosted, aliased onto ABA's q, qd and qdd (shared_slots.hpp),
// so switching integrators steps another list over the same state. The first
// Algorithm naming a SharedAs tag carves it, so each comes before its readers:
// ABA first, broad phase before narrow phase, attachments last.
using RegisteredAlgorithms = util::TypeList<
    aba::ABAAlgorithm,
    euler::EulerAlgorithm,
    broad_phase::BroadPhaseAlgorithm,
    narrow_phase::NarrowPhaseAlgorithm,
    joint_limit::JointLimitAlgorithm,
    contact_solver::ContactSolverAlgorithm,
    verlet::VerletAlgorithm,
    midpoint::MidpointAlgorithm,
    rk4::RK4Algorithm,
    clock::ClockAlgorithm,
    attachment::AttachmentAlgorithm>;

// The SimContext every hosted Algorithm lives in.
using RegisteredSimContext =
    engine::context::SimContextForT<RegisteredAlgorithms>;

}  // namespace achilles::algorithms
