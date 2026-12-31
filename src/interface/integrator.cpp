// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for interface/integrator.hpp.

#include "interface/integrator.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/step_lists.hpp"

namespace achilles::interface {

namespace {

// The ticks of an integrator whose list depends on the contact solve, in
// ContactSolver's order.
template <template <typename> class ListWith>
constexpr SolverSteps kStepsWith = {
    &StepIntegrator<ListWith<algorithms::NewtonSolve>>,
    &StepIntegrator<ListWith<algorithms::CgSolve>>,
};

// The ticks of an integrator whose list has no contact solve: the same one for
// every solver.
template <typename StepList>
constexpr SolverSteps kStepsWithout = {
    &StepIntegrator<StepList>,
    &StepIntegrator<StepList>,
};

}  // namespace

constexpr std::
    array<IntegratorEntry, static_cast<std::size_t>(Integrator::kCount)>
        kIntegrators = {{
            {Integrator::kSemiImplicitEuler,
             "euler",
             kStepsWith<algorithms::SemiImplicitEulerWith>},
            {Integrator::kVelocityVerlet,
             "verlet",
             kStepsWithout<algorithms::VelocityVerlet>},
            {Integrator::kImplicitMidpoint,
             "midpoint",
             kStepsWithout<algorithms::ImplicitMidpoint>},
            {Integrator::kRungeKutta4,
             "rk4",
             kStepsWithout<algorithms::RungeKutta4>},
            {Integrator::kImplicitFast,
             "implicitfast",
             kStepsWith<algorithms::ImplicitFastWith>},
        }};

namespace {

// Whether kIntegrators lists every Integrator in enum order.
//
// Returns: true when it does.
// Example: static_assert(IntegratorsIndexedByEnum());
consteval bool IntegratorsIndexedByEnum() {
  for (std::size_t i = 0; i < kIntegrators.size(); ++i) {
    if (static_cast<std::size_t>(kIntegrators[i].integrator) != i) {
      return false;
    }
  }
  return true;
}
static_assert(
    IntegratorsIndexedByEnum(),
    "kIntegrators must list every Integrator, in enum order"
);

}  // namespace

const IntegratorEntry& EntryFor(Integrator integrator) {
  return kIntegrators[static_cast<std::size_t>(integrator)];
}

IntegratorStepFn StepFnFor(
    Integrator integrator, algorithms::contact_solver::ContactSolver solver
) {
  return EntryFor(integrator).steps[static_cast<std::size_t>(solver)];
}

std::string_view NameOf(Integrator integrator) {
  return EntryFor(integrator).name;
}

std::optional<Integrator> IntegratorFromName(std::string_view name) {
  for (const IntegratorEntry& entry : kIntegrators) {
    if (entry.name == name) {
      return entry.integrator;
    }
  }
  return std::nullopt;
}

}  // namespace achilles::interface
