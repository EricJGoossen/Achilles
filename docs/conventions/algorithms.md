# Algorithms

The math that operates on the data. Each algorithm has its own folder with
1-3 files: `*_data`, `*_ops` and `*_step`.

## `*_data.hpp`: declarations only

- One `enum class <Algo>Field : uint8_t`, grouped by role (inputs, state,
  scratch, outputs) and ending in `kCount`, followed by
  `static_assert(FieldEnumLike)`.
- One `<Algo>FieldTraits<F>` specialization per field:
  - Required: `Assembler`, from `sim_types.hpp`, and `Layout`.
  - Optional: `SharedAs`, `Ordering`, `Indexing` and `Buffering`.
  - `kName` only on fields loaded from `.arow` or read by sensors.
- Then `static_assert(FieldTraitsLike)`, and the view and topology aliases,
  each with its concept check.
- If the algorithm reads config, its own `<Algo>Config` struct of plain
  values (`ABAConfig`).
- The file ends with `using <Algo>Algorithm = engine::Algorithm<...>`,
  checked with `AlgorithmLike`, so naming an algorithm needs only its data.
- No functions, ops or metaprogramming.

## `*_ops.hpp`: math on one row group

- Each op is a struct with:
  - `FieldEnum`.
  - `kInputs` and `kOutputs` as `ArgData` arrays, each entry naming a field
    and whether it reads the target or parent row.
  - A `const operator()`: inputs by `const&`, then outputs by pointer, in
    the same order as the arrays.
- Seeding the base row uses the optional `kInitInputs`, `kInitOutputs` and
  `Initialize`.
- Each op is followed by `static_assert`s for `OpLike` and
  `OpFitsViewLike`, plus `OpHasInit` if it has `Initialize`.
- An op sees only its arguments. It has no traversal, no row indexing, no
  loops over rows, and no fields from another algorithm.
- The only state is immutable parameters set in the constructor.
- Math goes through domain types and stays branchless.
- Ops in one algorithm may share a common base.

## `*_step.hpp`: wiring only

- Each step is a struct with `FieldEnum` and a
  `static Step(sim_state, sim_config, dt)` templated on `SimContextLike`.
  A step that reads config takes its own `const <Algo>Config&`; every other
  step takes `const auto&`.
- The body fetches the view and topology, builds the ops from config, and
  makes one `engine::op_invoker::Step(Ops<OpWalk<Op, Traversal>...>)` call.
- A step may make other engine calls, such as flipping a buffer's parity,
  but has no loops, conditions or math.
- Traversal aliases are chosen here.
- Steps in one algorithm may share a common base.
- No step lists: every list of steps, and every repeat count, lives in
  `step_lists.hpp`.

## Sharing

- Algorithms never include each other.
- Algorithms never share data directly: shared data goes through the
  engine's `SharedAs` feature.
- Anything that depends on several algorithms goes in the shared top-level
  files below. Those are list definitions, shared definitions and aliases
  for the engine, with no logic.

## Top-level files

- `sim_types.hpp`: the concrete types the sim runs on: the scalar and batch
  types and lane count, the domain types at those scalars, every domain
  type's assembler, and the shape constants. Nothing else.
- `shared_slots.hpp`: only forward-declared tag structs, named
  `<Quantity>Slot` after the physical quantity, never after an algorithm.
  Every algorithm sharing a tag agrees on its assembler and ordering.
- `registry.hpp`: the hosting list, one `TypeList` of every hosted
  algorithm. An algorithm comes before any that read its shared slots,
  because the first to name a slot owns it. Hosting says what memory exists,
  not what runs.
- `step_lists.hpp`: every step list, built only from `TypeList`, `ConcatT`,
  `RepeatListT` and, for a stage that stops on a flag, a step that only calls
  `SimContext::StepWhile`, plus their repeat counts. Each tick advances the
  clock exactly once, at the end.
- `attachment_kinds/`: the glue between the attachment algorithm and the
  rest: the registered kinds, and which field holds each sim quantity
  (`attachment_bindings.hpp`). It names other algorithms' fields, so only
  data files are included from it.
- `base/`: base classes for steps and ops that several algorithms share,
  such as `EveryRowStep`.
- `row_sets/`: orderings for rows other than one per joint, such as
  collision pairs, shared by several algorithms, plus the field-name tags
  they read.
- Algorithm folders include only `sim_types.hpp`, `shared_slots.hpp`,
  `row_sets/`, `base/` and `attachment_kinds/` from the top level, never the
  hosting or step lists. The top-level files may include any algorithm.
- The whole sim's config and the integrator choice live in `interface/`
  (`sim_config.hpp`, `integrator.hpp`), not here.

## Concrete types

`sim_types.hpp` sets every concrete data type, so changing a scalar or
vector type across the sim is a one-line edit. `domain` and `engine` stay
templated on these types.

## Constants

- Shape constants, which size fields or set memory layout (contact slots,
  collision group count), go in `sim_types.hpp`.
- Repeat counts, which say how many times a step list repeats a stage
  (solver iterations), go in the top-level step-list file, next to the list
  that repeats.

## Keeping the folder tidy

`algorithms/` holds two things: algorithms, and the composition that says
how they fit together. Everything else belongs in another layer.

- **An algorithm owns fields.** A folder with no fields of its own is not an
  algorithm: it is composition (a top-level file), shared base classes
  (`base/`), or glue (`attachment_kinds/`).
- **One scheme, one folder.** Ops that only make sense together, like an
  integrator's stages, share one algorithm. An algorithm with one op that
  only one scheme uses merges into that scheme.
- **Each file holds only its own kind of thing.** Ops never live in a step
  file, steps never live in an ops file, and algorithm aliases, configs and
  view aliases live only in data files.
- **Anything two algorithms both need moves up.** A shape, constant, type
  alias or assembler used by more than one algorithm goes in
  `sim_types.hpp`; shared data goes through a slot in `shared_slots.hpp`. An
  algorithm never includes another to borrow one.
- **Nothing user-facing.** Strings from the user, the whole sim's config and
  runtime choices like the integrator live in `interface/`.
- **No new top-level files or folders** beyond `sim_types.hpp`,
  `shared_slots.hpp`, `registry.hpp`, `step_lists.hpp`, `base/`, `row_sets/`
  and `attachment_kinds/` without Eric's approval.
