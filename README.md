# Achilles

A C++20 articulated rigid-body dynamics engine. Achilles loads a jointed
scene from a YAML `.arow` file and runs forward dynamics on it with the
Articulated Body Algorithm (ABA). It integrates the result at a fixed
timestep, and simulates sensors on it -- cameras render the scene headless
on the GPU.

The engine is built around compile-time contracts (C++20 concepts). Each
algorithm is written as small, typed **Ops** that the engine runs over the
joint tree in a planned memory layout, so adding a new algorithm doesn't
mean writing a new hand-rolled loop.

## Quick start

```bash
scripts/run-two-joint-arm.sh              # build, then run the demo arm in a window
```

This builds the `two_joint_arm` example (its own program,
[examples/two_joint_arm/two_joint_arm.cpp](examples/two_joint_arm/two_joint_arm.cpp)) as an
optimized binary in `build-release/` and runs it against
[examples/two_joint_arm/two_joint_arm.arow](examples/two_joint_arm/two_joint_arm.arow) with
[examples/two_joint_arm/sim_config.yaml](examples/two_joint_arm/sim_config.yaml), with RK4 at a
2 ms step. It opens a window for the arm through its camera, one for both
joints' angles and one for their rates; close them, or Ctrl-C, to stop.
`--headless` runs the sim without them, and `--seconds N` stops it after N
sim seconds. Achilles itself is a library (`achilles_lib`, and
`achilles::display` for the windows). The display that draws a scene's sensors
lives outside the sim ([include/display/](include/display/)), on the same
handles any caller uses.

```bash
scripts/run-dominoes.sh           # contact demo: a chain of growing dominoes
scripts/run-waypoint-robot.sh          # actuator demo: a robot driving a loop
scripts/run-ball-balance.sh       # control demo: balancing a ball on a plate
scripts/run-maze.sh               # sensing demo: a robot finding its way out
scripts/run-pan-tilt.sh           # camera demo: a camera on a pan-tilt rig
scripts/run-three-joint-arm.sh    # a three-joint chain, in the viewer
scripts/run-asymmetric-two-joint-arm.sh  # a non-planar two-joint arm, in the viewer
```

The contact demo runs
[examples/dominoes/dominoes.arow](examples/dominoes/dominoes.arow): ten
dominoes, each 1.25 times the size of the one before, the first knocking over
the second and so on down the row. These build optimized binaries into
`build-release/` (a debug build is too slow for real time with collision on)
and run with semi-implicit Euler, the only integrator that runs collision and
the contact solver so far, and the library's default.

## Building

### Dependencies

Fetched automatically by CMake (`FetchContent`):

| Library    | Version | Used for                         |
|------------|---------|----------------------------------|
| yaml-cpp   | 0.8.0   | `.arow` and config loading       |
| GoogleTest | 1.14.0  | Test suite                       |

Needed on the system:

- CMake ≥ 3.16, Ninja, and a C++20 compiler (CI uses Clang)
- OpenGL and EGL development headers (`libgl1-mesa-dev`), for the camera
  sensors' GPU. `-DACHILLES_WITH_GPU=OFF` builds without them; a scene
  with a camera then fails at `Init()`.
- [xsimd](https://github.com/xtensor-stack/xsimd), installed as headers
- clang-format / clang-tidy 18, only for the lint targets

The easiest setup is the devcontainer in [.devcontainer/](.devcontainer/).
It has every dependency and the pinned LLVM tools, and it turns on the
pre-commit hook. CI uses the same image.

### Commands

```bash
cmake -S . -B build -G Ninja                     # Debug by default
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

CMake options:

- `BUILD_TESTS` (default `ON`): build the GoogleTest suite.
- `ENABLE_CCACHE` (default `ON`): use ccache if it's installed.
- `ACHILLES_WITH_GPU` (default `ON`): render camera sensors on the GPU,
  headless, through EGL.
- `ACHILLES_OPTIMIZE_DEBUG` (default `ON`): Debug builds at `-O1`, fast
  enough to debug in real time; `OFF` is `-O0`.

## Usage

Achilles is a library: a program drives a simulation from code through
`achilles::interface::Simulation`
([include/interface/simulation.hpp](include/interface/simulation.hpp)), as
every example under [examples/](examples/) does:

```cpp
achilles::interface::Simulation sim;
sim.LoadArowFile("scene.arow");
sim.LoadConfigFile("sim_config.yaml");  // optional
sim.Init();
while (sim.Time() < 10.0) {  // seconds of sim time
  sim.Step(1.0F / 120.0F);
}
```

`LoadArowFile`, `Init` and `Step` throw when they can't do what was asked,
such as for a malformed scene. A bad sim config only prints a warning, and
its defaults are used.

To watch any scene without writing a program, the viewer example opens a
window for every sensor it has (built with the display):

```
build/viewer <scene.arow> [sim_config.yaml] [--dt seconds] [--integrator name] [--seconds N]
```

Every camera's window, in the viewer and in each example, flies the camera:
W/A/S/D to move, E/Q up and down, Shift for faster, and a drag to look
around. It sets the pose of the joint the camera is attached to outright, so
each example's camera sits on a welded `camera_mount` of its own.

### Scene files (`.arow`)

A `.arow` file names an archetype and lists its joints. Each joint has a
`parent` (`null` for the root) and a `fields` map with its initial state:
joint subspace and activation mask, fixed joint transform, rigid-body
inertia, position, velocity, torque, and optional `visual_extents` /
`visual_color` / `visual_shape` (0 box, 1 sphere, 2 cylinder) /
`visual_pose` (the drawn shape's offset from the joint, like
`collision_pose`) for the cameras. A joint can name a `visual_mesh`, a
Wavefront `.obj`, in place of `visual_shape`: `visual_extents` is then its
scale, and `visual_color` tints it (zero leaves its own colors). The demo scene has a comment on every
field. The loader is in
[include/interface/archetype_loader.hpp](include/interface/archetype_loader.hpp).

### Simulation config

`sim_config.yaml` holds global parameters. For now that's
`base_acceleration`: the fixed base's acceleration, which every body feels
the opposite of. For ordinary gravity, set it to minus gravity -- +9.8 along
whichever axis is up in the scene. Achilles has no built-in up: most examples
are Z-up, so gravity pulls down -Z and the setting is +9.8 on Z:

```yaml
base_acceleration:
  angular: [0, 0, 0]
  linear: [0, 0, 9.8]
```

[examples/dominoes](examples/dominoes/sim_config.yaml) and
[examples/waypoint_robot](examples/waypoint_robot/sim_config.yaml) are Y-up
instead, with `linear: [0, 9.81, 0]`, so gravity pulls down -Y there. A
scene's sensors and cameras read in its own axes, so match their mounts to
the scene's up.

## Architecture

```
include/
  domain/      Math and spatial-algebra value types (Vector3/6, Quaternion,
               Matrix, spatial Transform/Inertia/Dual), geometry (Box,
               Rectangle, Segment), archetypes, joint topology, sensors and
               actuators
  policy/      The interchangeable parts the engine is built from, picked at
               compile time: traversals, orderings, layouts, indexing,
               buffering
  engine/      The generic runtime: field/op/algorithm contracts, memory
               (arena, allocator, buffers), views, the op invoker and the
               sim context
  algorithms/  The concrete algorithms and the registry that lists them
    aba/         Articulated Body Algorithm -> joint accelerations
    euler/       Semi-implicit Euler: velocity, then position
    verlet/, midpoint/, rk4/  The other integrators' own steps
    broad_phase/ Collision broad phase: sphere-swept-box shapes -> world
                 bounds -> filtered candidate-pair bitmask
    narrow_phase/ Collision narrow phase: candidate pairs -> up to 4 contacts
                 per pair (normal, per-slot distance/point/active bit),
                 MuJoCo/MJX-style; barrels for omni wheels' rollers
    contact_solver/ MuJoCo's soft-constraint contact solver (primal CG,
                 pyramidal condim 3): contacts -> constrained joint
                 accelerations
  interface/   Loaders, the integrator choice and the Simulation facade
  util/        SIMD helpers, template metaprogramming, I/O, and
               gl/ -- the camera sensors' GPU (headless OpenGL through EGL)
src/           Implementations matching include/
tests/         One GoogleTest executable per header
```

The main pieces:

- **Ops** ([include/engine/spec/op_contract.hpp](include/engine/spec/op_contract.hpp)):
  a function object that states which fields it reads (`kInputs`) and
  writes (`kOutputs`), and whether each one comes from the target joint
  or its parent. The engine gathers those arguments and passes them to
  `operator()`. If an Op needs to seed state at the root, it can also
  define `Initialize`.
- **Traversals** ([include/policy/traversal/](include/policy/traversal/)):
  set the order Ops run in over the joint tree. The options include a
  forward or backward tree walk, a flat linear pass, and a pair walk that
  checks one row against a whole SIMD lane group at a time. A field holds
  one value per row by default; naming
  `Indexing = policy::indexing::GroupIndexing<Lanes>` in its Traits gives it
  one value per lane group of its ordering's rows instead -- e.g. a bitmask
  of which pairs in that group overlap
  ([include/policy/indexing/](include/policy/indexing/)).
  `GlobalIndexing` gives a field one value for the whole sim (a dot
  product, a step length), updated by a `GlobalTraversal` pass. An output
  that lands on one row for a whole lane group -- a pair walk's source
  row, or a `GlobalIndexing` field from a batched pass -- is a reduction:
  each call adds the sum of its lanes into it.
- **Registry** ([include/algorithms/registry.hpp](include/algorithms/registry.hpp)):
  the list of algorithms the simulation hosts -- what memory exists.
  Shared fields are aliased from one algorithm to the next, so nothing is
  copied between them. Adding an algorithm takes one line here.
- **Integrators** ([include/algorithms/step_lists.hpp](include/algorithms/step_lists.hpp)):
  what one tick runs, as an ordered list of Steps over the hosted
  algorithms; [include/interface/integrator.hpp](include/interface/integrator.hpp)
  names the choices. Semi-implicit Euler (the default) runs MuJoCo's
  `mj_step` order: ABA, the collision broad and narrow phases, the contact solver
  (which replaces ABA's accelerations with constrained ones), the sensors,
  then Euler's velocity and position updates. `Setup` runs once when the sim
  is built, for constants taken from the initial pose.

## Development

```bash
cmake --build build --target check-format         # clang-format (src/, include/, examples/)
cmake --build build --target check-tidy           # clang-tidy (src/, include/, examples/, tests/)
cmake --build build --target check-tidy-analyzer  # Clang Static Analyzer, google-runtime-int (slow)
scripts/check-tidy.sh --since main                # clang-tidy on files affected since main only
```

`check-tidy` runs as many clang-tidy jobs as both the cores and the
available memory allow (2 GB each); set `CHECK_TIDY_JOBS` to override.

- **Pre-commit hook:** [.githooks/pre-commit](.githooks/pre-commit) blocks
  commits that aren't clang-format clean. The devcontainer turns it on.
  Anywhere else, run `git config core.hooksPath .githooks`.
- **CI:** [.github/workflows/ci.yml](.github/workflows/ci.yml) runs format,
  conventions, tidy, tidy-analyzer, and build & test on every PR and on
  every push to `main`.
- **Tests:** read [docs/conventions/testing.md](docs/conventions/testing.md) before adding a
  test. Any new `tests/*.cpp` file is picked up and registered with CTest
  automatically.

## License

Copyright (c) 2026 Eric J. Goossen.

Achilles is licensed under the
[PolyForm Noncommercial License 1.0.0](LICENSE). You may use, modify, and
share it for noncommercial purposes such as personal projects, research,
and education.

**Commercial use requires a separate paid license.** For commercial
licensing, contact Eric J. Goossen via <https://ericjgoossen.com>.

Versions published before this change were released under the Apache
License 2.0; this license applies to this version and all later versions.
