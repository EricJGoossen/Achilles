# contact_solver_step.hpp

## Role

The stages of the soft-constraint contact solver, MuJoCo's primal CG: set
up rows, then iterate direction, line search and update, then hand the
constrained acceleration back to ABA. The iterations are step lists, not
loops.

## Connections

- Every stage derives from `SolverStep`, which runs one `engine::op_invoker::Step`
  over the solver's view with both the joint topology and the collision pair
  topology (`algorithms/row_sets/collision_pairs.hpp`), and a gate on
  `kContactActive`: the pair passes (`PairBatched`) visit only lane groups
  with a contact this tick.
- Reads ABA's factors and body state, the narrow phase's contacts and the
  joint limit rows through shared slots.
- `Solve` is part of the `SemiImplicitEuler` tick list; `InvWeightStep` is
  part of `Setup` (`algorithms/step_lists.hpp`).
- `FinishStep` writes the constrained `qacc` into ABA's `qdd`, which the
  integrators then read.

## Invariants

- `Solve` runs after ABA and the collision pipeline in the same tick, and
  before sensing and integration.
- `kContactSolverIterations` and `kLineSearchIterations` set how many times
  the iteration lists repeat.
- `InvWeightStep` needs ABA to have run at the initial pose first.
- Gating the pair passes changes no result: a row without a contact has
  `D = 0` and a zero residual (`SetupRowsOp`), so it adds nothing to a sum,
  and every pass that reads per-pair rows is gated the same way.

## Pitfalls

- Each extra iteration adds a full direction, line search and update to
  every tick.
- Contact only exists in integrators whose tick list includes `Solve`.
- A new pair op must keep the gating invariant: zero contribution from a row
  without a contact, and per-pair outputs read only by gated passes.

## When changing it

- `contact_solver_ops.hpp` and `contact_solver_data.hpp`.
- `algorithms/step_lists.hpp` if the stages or their order change.
- `tests/algorithms_contact_solver_contact_solver_step.cpp`.
