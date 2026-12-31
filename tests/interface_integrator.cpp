// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers interface::Integrator's table: each integrator's name and tick,
// looked up by enum or by name.
#include <gtest/gtest.h>

#include <cstddef>
#include <set>
#include <string_view>

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/step_lists.hpp"
#include "interface/integrator.hpp"

using achilles::algorithms::contact_solver::ContactSolver;
using achilles::interface::EntryFor;
using achilles::interface::Integrator;
using achilles::interface::IntegratorEntry;
using achilles::interface::IntegratorFromName;
using achilles::interface::kIntegrators;
using achilles::interface::NameOf;
using achilles::interface::StepFnFor;
using achilles::interface::StepIntegrator;

// Every entry's name must look up to that same entry -- this is the one
// mapping the CLI, the long-horizon test and Simulation all go through.
TEST(IntegratorTable, EveryNameRoundTripsToItsOwnIntegrator) {
  for (const IntegratorEntry& entry : kIntegrators) {
    EXPECT_EQ(IntegratorFromName(entry.name), entry.integrator) << entry.name;
    EXPECT_EQ(NameOf(entry.integrator), entry.name);
  }
}

// Duplicate names would make IntegratorFromName silently return the first.
TEST(IntegratorTable, NamesAreUnique) {
  std::set<std::string_view> names;
  for (const IntegratorEntry& entry : kIntegrators) {
    EXPECT_TRUE(names.insert(entry.name).second) << entry.name;
  }
}

// A wrong or empty name finds nothing, not the first integrator.
TEST(IntegratorTable, UnknownNameIsNotAnIntegrator) {
  EXPECT_FALSE(IntegratorFromName("not-an-integrator").has_value());
  EXPECT_FALSE(IntegratorFromName("").has_value());
}

// Each lookup by enum reaches the integrator's own entry, and its tick is
// that integrator's step list: what Simulation::SetIntegrator resolves once.
TEST(IntegratorTable, LookupsByEnumReachTheIntegratorsOwnEntry) {
  for (const IntegratorEntry& entry : kIntegrators) {
    EXPECT_EQ(EntryFor(entry.integrator).integrator, entry.integrator);
    EXPECT_EQ(NameOf(entry.integrator), entry.name);
    for (const ContactSolver solver :
         {ContactSolver::kNewton, ContactSolver::kCG}) {
      EXPECT_EQ(
          StepFnFor(entry.integrator, solver),
          entry.steps[static_cast<std::size_t>(solver)]
      );
    }
  }
  EXPECT_EQ(StepFnFor(Integrator::kRungeKutta4), &StepIntegrator<achilles::algorithms::RungeKutta4>);
  EXPECT_EQ(NameOf(Integrator::kSemiImplicitEuler), "euler");
}

// Only a tick that solves contacts depends on the solver, and the default is
// CG.
TEST(IntegratorTable, TheContactSolverPicksOnlyASolvingTick) {
  EXPECT_NE(
      StepFnFor(Integrator::kSemiImplicitEuler, ContactSolver::kNewton),
      StepFnFor(Integrator::kSemiImplicitEuler, ContactSolver::kCG)
  );
  EXPECT_EQ(
      StepFnFor(Integrator::kSemiImplicitEuler),
      StepFnFor(Integrator::kSemiImplicitEuler, ContactSolver::kCG)
  );
  EXPECT_EQ(
      StepFnFor(Integrator::kRungeKutta4, ContactSolver::kNewton),
      StepFnFor(Integrator::kRungeKutta4, ContactSolver::kCG)
  );
}
