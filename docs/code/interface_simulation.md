# simulation.hpp

## Role

The object a user drives: load the `.arow` and config, `Init`, `Step`, and
look up handles. Owns the archetypes, the built sim and the selected
integrator.

## Connections

- Loads through `interface/archetype_loader.hpp` and
  `interface/sim_config_loader.hpp`.
- `Init` builds the sim with `engine::allocation::SimAllocatorForT` over the
  hosting list, configures every attachment (`interface/attachments.hpp`),
  then runs `algorithms::Setup`.
- `Step` calls the tick that `SetIntegrator` and `LoadConfigFile` resolved
  through `interface/integrator.hpp` for the integrator and the config's
  contact solver, over the tick lists in `algorithms/step_lists.hpp`.
- `Sensor`, `Actuator` and `State` build handles
  (`attachment_handle.hpp`, `state_handle.hpp`) from names, through
  `domain::archetype::ArchetypeSet`.
- Examples and the display use only this object and its handles.

## Invariants

- Lifecycle: load, then `Init`, then `Step`. `Init` again rebuilds
  everything and invalidates every handle taken before.
- The integrator is resolved once, so `Step` never branches on it.
- The same seed gives the same run on the same build; `Seed()` reports the
  one drawn when none was given.
- `Time()` and `StepCount()` come from the sim clock and advance only on a
  successful `Step`.

## Pitfalls

- `LoadArowFile`, `Init`, `Step` and the handle lookups all throw. A
  throwing `Init` leaves the sim uninitialized. `LoadConfigFile` never
  throws: a bad config falls back to defaults with a warning.
- `Context()` and `Archetypes()` bypass the handles; nothing keeps a raw
  write consistent.

## When changing it

- `examples/` and `include/display/`, which call it.
- [interface.md](../conventions/interface.md).
- `tests/interface_simulation.cpp`.
