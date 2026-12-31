# contact_solver_step.hpp

## Role

The stages of the soft-constraint contact solver, MuJoCo's primal Newton
or CG: set up rows, then iterate direction, line search and update, then
hand the constrained acceleration back to ABA. `ContactSolveWith<Solver>`
(`algorithms/step_lists.hpp`) is each solver's whole solve. Iterations past
the first stop once converged (`engine::context::RepeatWhileStep` on
`kContinue`).

## Connections

- Every stage derives from `SolverStep`, which runs one `engine::op_invoker::Step`
  over the solver's view with both the joint topology and the collision pair
  topology (`algorithms/row_sets/collision_pairs.hpp`).
- Reads ABA's factors and body state, the narrow phase's contacts and the
  joint limit rows through shared slots.
- `ContactSolveWith<Solver>` is part of the `SemiImplicitEulerWith<Solver>`
  tick list; `InvWeightStep` is part of `Setup`
  (`algorithms/step_lists.hpp`).
- `NewtonFactorStep` factors H once per tick, after the warmstart; the
  `NewtonUpdateStep`s after it reuse the factors.
- `FinishStep` writes the constrained `qacc` into ABA's `qdd`, which the
  integrators then read.

## Invariants

- `ContactSolve` runs after ABA and the collision pipeline in the same tick, and
  before sensing and integration.
- At most `kContactSolverIterations` iterations, the first always; each runs
  `kLineSearchIterations` line-search steps.
- Every update ends in `ConvergedOp`, which writes `kContinue` for the next
  check.
- `InvWeightStep` needs ABA to have run at the initial pose first.

## Pitfalls

- Each extra iteration adds a full direction, line search and update to
  the tick.
- In floats the improvement rarely gets below about `1e-8`; a tolerance
  that low runs most solves to the cap.
- The Hessian drops cross terms between two moving bodies in contact, so
  Newton converges more slowly there, though still to the same answer.
- Newton keeps one tick's first factors, so where contacts change state
  during the solve it can reach the iteration cap short of converged:
  `waypoint_robot`'s wheels slip more with it than with CG.
- Contact only exists in integrators whose tick list includes
  `ContactSolve`.

## When changing it

- `contact_solver_ops.hpp` and `contact_solver_data.hpp`.
- `algorithms/step_lists.hpp` if the stages or their order change.
- `tests/algorithms_contact_solver_contact_solver_step.cpp`.
