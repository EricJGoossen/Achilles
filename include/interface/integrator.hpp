// Which integrator a tick runs: the choices, their names, and the function
// each resolves to once, so stepping never branches on the choice.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "algorithms/registry.hpp"
#include "algorithms/sim_types.hpp"
#include "algorithms/step_lists.hpp"
#include "interface/sim_config.hpp"

namespace achilles::interface {

// Which integrator a tick runs. Every integrator's fields are hosted all
// the time (registry.hpp), so this can change between any two ticks. See
// each algorithm's own *_step.hpp for its derivation and tradeoffs:
//
// kSemiImplicitEuler -- ABA, collision and the contact solver, then the
// Euler velocity kick and position update (algorithms/euler).
// One ABA evaluation per tick.
//
// kVelocityVerlet (algorithms/verlet) -- ABA -> half kick -> full drift
// -> ABA -> half kick. Two ABA evaluations; one order better than Euler
// for the position-dependent part of the dynamics, but ABA's velocity-
// dependent bias terms are evaluated at an extrapolated velocity.
//
// kImplicitMidpoint (algorithms/midpoint) -- the time-symmetric scheme:
// ABA at the average of the old and new state, converged by fixed-point
// iteration (four ABA evaluations).
//
// kRungeKutta4 (algorithms/rk4) -- classical RK4: four ABA evaluations,
// fourth-order accurate. MuJoCo points at RK4 for energy-conserving
// systems specifically.
//
// kImplicitFast is MuJoCo's own recommended default, and for *this*
// engine it is deliberately identical to kSemiImplicitEuler. That is not
// a stub: implicitfast's whole content is integrating the *non*-RNE
// velocity-dependent forces implicitly -- joint damping, actuator and
// fluid-drag terms -- while explicitly dropping the Coriolis/centripetal
// derivatives that MuJoCo's full `implicit` keeps. This engine models none
// of those forces (no damping coefficient, no actuators, no fluid), so
// implicitfast's D matrix is identically zero here and the scheme
// collapses to semi-implicit Euler exactly. It is named separately anyway
// so a benchmark across "every MuJoCo integrator" can report it honestly
// rather than quietly omitting it -- and so that the day joint damping is
// added, there is an obvious place for it to become real.
enum class Integrator : std::uint8_t {
  kSemiImplicitEuler,
  kVelocityVerlet,
  kImplicitMidpoint,
  kRungeKutta4,
  kImplicitFast,

  kCount
};

using IntegratorStepFn = void (*)(
    const algorithms::RegisteredSimContext&,
    const SimConfig&,
    algorithms::ScalarOperationT
);

// One tick of StepList -- what an IntegratorStepFn points at.
template <typename StepList>
void StepIntegrator(
    const algorithms::RegisteredSimContext& sim_context,
    const SimConfig& sim_config,
    algorithms::ScalarOperationT dt
) {
  sim_context.template Step<StepList>(dt, sim_config);
}

// Every Integrator's name and tick, indexed by the enum. A caller resolves
// an Integrator to its IntegratorStepFn once (StepFnFor) and calls that per
// tick, so choosing an integrator costs nothing on the step path.
struct IntegratorEntry {
  Integrator integrator;
  std::string_view name;
  IntegratorStepFn step;
};

inline constexpr std::
    array<IntegratorEntry, static_cast<std::size_t>(Integrator::kCount)>
        kIntegrators = {{
            {Integrator::kSemiImplicitEuler,
             "euler",
             &StepIntegrator<algorithms::SemiImplicitEuler>},
            {Integrator::kVelocityVerlet,
             "verlet",
             &StepIntegrator<algorithms::VelocityVerlet>},
            {Integrator::kImplicitMidpoint,
             "midpoint",
             &StepIntegrator<algorithms::ImplicitMidpoint>},
            {Integrator::kRungeKutta4,
             "rk4",
             &StepIntegrator<algorithms::RungeKutta4>},
            {Integrator::kImplicitFast,
             "implicitfast",
             &StepIntegrator<algorithms::ImplicitFast>},
        }};

namespace detail {
consteval bool IntegratorsIndexedByEnum() {
  for (std::size_t i = 0; i < kIntegrators.size(); ++i) {
    if (static_cast<std::size_t>(kIntegrators[i].integrator) != i) {
      return false;
    }
  }
  return true;
}
}  // namespace detail
static_assert(
    detail::IntegratorsIndexedByEnum(),
    "kIntegrators must list every Integrator, in enum order"
);

constexpr const IntegratorEntry& EntryFor(Integrator integrator) {
  return kIntegrators[static_cast<std::size_t>(integrator)];
}

constexpr IntegratorStepFn StepFnFor(Integrator integrator) {
  return EntryFor(integrator).step;
}

constexpr std::string_view NameOf(Integrator integrator) {
  return EntryFor(integrator).name;
}

// The Integrator called `name` (kIntegrators' names), or std::nullopt.
constexpr std::optional<Integrator> IntegratorFromName(std::string_view name) {
  for (const IntegratorEntry& entry : kIntegrators) {
    if (entry.name == name) {
      return entry.integrator;
    }
  }
  return std::nullopt;
}

}  // namespace achilles::interface
