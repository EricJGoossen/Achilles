# step_lists.hpp

## Role

What runs. Every integrator's tick list, the setup list run once at init,
and the step lists inside them (effort, collision, sensing, the contact
solve), with their repeat counts.

## Connections

- Composed from every algorithm's step file.
- `interface/integrator.hpp` turns the selected integrator into the tick
  list's step function once; `interface::Simulation` calls it every `Step()`
  and runs `Setup` at `Init()`.
- Hosting is separate: `registry.hpp` decides what memory exists.

## Invariants

- Every tick list starts with `Effort`: actuators drive, then
  `aba::SwapTorqueStep` hands ABA their torque.
- Every tick list ends with `clock::TickStep`, so the whole tick reads the
  time it started from.
- Sensing runs once per tick, at the tick's starting state, after any solve
  and before anything integrates.
- `Setup` runs ABA at the initial pose before the contact solver's
  `InvWeightStep` and before the attachments start.

## Pitfalls

- Only `SemiImplicitEuler` (and `ImplicitFast`, which equals it) runs the
  collision pipeline and contact solver. The other integrators have no
  contact.
- An integrator may run ABA several times per tick; the torque swap and
  sensing must still happen once.
- Each extra contact solver or line search iteration adds its stages to
  every tick.

## When changing it

- `interface/integrator.hpp` when an integrator is added or removed.
- `tests/algorithms_integrators.cpp`.
