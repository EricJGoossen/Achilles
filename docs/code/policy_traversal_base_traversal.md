# base_traversal.hpp

## Role

The ways a pass walks rows: forward or backward over a tree, linearly, over
a list's links, over one segment, or over pairs: every lane group, or only
those a gate opens (`GatedPairTraversal`). Each is built from a
source, range and scan policy (the source, range and scan policies), all resolved at compile
time, so each costs the same as a hand-written loop.

## Connections

- Named in step files as `OpWalk<Op, Traversal>`, for example ABA's
  `TreeTraversal<kForward, kLanes>`.
- Driven by `algorithm_step.hpp`, which hands it the op invoker plus
  everything the `Step` call got after the view.
- Walks a `domain::JointTopology` (`domain/topology/joint_topology.hpp`) or, for a
  linear pass, a bare row count.
- A gated pair pass takes a `PairGate` (`policy/scan/pair_scan.hpp`,
  built with `MakePairGate<F>(view)`) after the pair topology. The narrow
  phase gates on the broad phase's `kBoundsOverlap`, the contact solver on
  the narrow phase's `kContactActive`.

## Invariants

- `Stride` must match the op's lane count: `kLanes` for a batched op, 1 for
  a scalar one. The traversal walks `Size() / Stride` groups and divides
  parent rows by `Stride`.
- A batched tree pass relies on every row and its parent sitting in
  different lane groups (`JointTopology::IsBatchSafe`), which the tree
  orderings guarantee.
- A group's parent is either lane-aligned (lane `i` under lane `i` of the
  parent's group: an archetype's own joints, or 1:1 copies) or one shared
  row (copies attached to a single-copy joint). A shared row is handed as a
  `BroadcastIndex` naming only the lanes under it, so padding lanes add
  nothing to it (`ParentSource::SharedParent`). Which one is fixed by the
  topology at load.
- A forward tree pass relies on every parent coming before its child
  (`IsForwardSafe`).
- `InitOp` runs an op's `Initialize` once, at the base row, before its
  pass.
- A gated pair pass loads and stores nothing for a closed group. That's only
  right for an op whose reductions add exactly zero there, and whose per-pair
  outputs are read only by passes gated on the same field.
- A gate field is one word per pair lane group (`GroupIndexing`), written
  before the gated passes each tick. A group its writer skips must be cleared
  first (the narrow phase's `ClearContactsOp`).

## Pitfalls

- Every pass in a `Step` call is handed the gate, but only a
  `GatedPairTraversal` obeys it: a `PairTraversal` drops it, so a pass that
  clears every group can share the call.
- A wrong `Stride` compiles and silently reads the wrong rows.
- Callables of a batched tree pass take either source type: a group index
  or a `BroadcastIndex`.
- A tree traversal over a `LinearOrdering` field is only correct when the
  archetypes have no joint dependencies.
- Gating is a data-dependent branch per lane group, which needs Eric's
  approval for each pass that uses it.

## When changing it

- the source, range and scan policies for the building blocks.
- `tests/policy_traversal_row_traversal.cpp`, at lane sizes 4, 8 and 32, in both
  directions.
