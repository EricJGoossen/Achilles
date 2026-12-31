// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Which integrator a tick runs: the choices, their names, and the function
// each resolves to once, so stepping never branches on the choice.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/registry.hpp"
#include "algorithms/sim_types.hpp"
#include "interface/sim_config.hpp"

namespace achilles::interface {

// Which integrator a tick runs. Every integrator's fields are hosted at once
// (registry.hpp), so this can change between any two ticks. Each algorithm's
// *_step.hpp gives its derivation and tradeoffs.
enum class Integrator : std::uint8_t {
  kSemiImplicitEuler,  // ABA, collision, contacts, then Euler: one ABA a tick
  kVelocityVerlet,     // kick, drift, kick: two ABAs, second order
  kImplicitMidpoint,   // time-centered, fixed-point iterated: four ABAs
  kRungeKutta4,        // classical RK4: four ABAs, fourth order
  kImplicitFast,       // MuJoCo's default; here, semi-implicit Euler

  kCount
};

// One tick of some integrator, over the registered sim.
using IntegratorStepFn = void (*)(
    const algorithms::RegisteredSimContext&,
    const SimConfig&,
    algorithms::ScalarOperationT
);

// One tick of StepList: what an IntegratorStepFn points at.
//
// StepList: the integrator's step list (step_lists.hpp).
// sim_context: the sim.
// sim_config: the sim's config.
// dt: the tick's length, in s.
// Example: StepIntegrator<algorithms::RungeKutta4>(context, config, dt);
template <typename StepList>
void StepIntegrator(
    const algorithms::RegisteredSimContext& sim_context,
    const SimConfig& sim_config,
    algorithms::ScalarOperationT dt
) {
  sim_context.template Step<StepList>(dt, sim_config);
}

// One tick per ContactSolver, indexed by it.
using SolverSteps = std::array<
    IntegratorStepFn,
    static_cast<std::size_t>(algorithms::contact_solver::ContactSolver::kCount
    )>;

// One Integrator's name and ticks. A caller resolves an Integrator and
// ContactSolver to a step function once (StepFnFor) and calls that per tick,
// so choosing either costs nothing on the step path.
// Example: std::string_view name = EntryFor(Integrator::kRungeKutta4).name;
struct IntegratorEntry {
  Integrator integrator;  // which one
  std::string_view name;  // as config files spell it
  SolverSteps steps;      // its tick, per contact solver
};

// Every Integrator's entry, indexed by the enum. Defined in integrator.cpp, the
// one place every tick list is compiled: a file that only picks or names an
// integrator doesn't compile them all again.
extern const std::
    array<IntegratorEntry, static_cast<std::size_t>(Integrator::kCount)>
        kIntegrators;

// An Integrator's entry.
//
// integrator: the integrator.
// Returns: its entry in kIntegrators.
// Example: const IntegratorEntry& entry = EntryFor(Integrator::kRungeKutta4);
const IntegratorEntry& EntryFor(Integrator integrator);

// An Integrator's tick, resolved once so the step path holds a plain pointer.
//
// integrator: the integrator.
// solver: the contact solver its tick runs, if it runs one.
// Returns: its step function.
// Example: IntegratorStepFn step = StepFnFor(Integrator::kRungeKutta4);
IntegratorStepFn StepFnFor(
    Integrator integrator,
    algorithms::contact_solver::ContactSolver solver =
        algorithms::contact_solver::ContactSolver::kCG
);

// An Integrator's name, as config files and logs spell it.
//
// integrator: the integrator.
// Returns: its name, e.g. "rk4".
// Example: std::cout << NameOf(integrator);
std::string_view NameOf(Integrator integrator);

// The Integrator a name spells.
//
// name: one of kIntegrators' names.
// Returns: the Integrator, or std::nullopt for an unknown name.
// Example: auto integrator = IntegratorFromName("verlet");
std::optional<Integrator> IntegratorFromName(std::string_view name);

}  // namespace achilles::interface
