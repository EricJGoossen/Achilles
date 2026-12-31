# mesh_library.hpp

## Role

The triangle meshes bodies are drawn as, beyond the unit shapes.
`TriangleMesh` is one mesh, with a diffuse and an emission color per vertex.
`MeshLibrary::Get()` holds every mesh loaded, for the process.

## Connections

- `interface/archetype_loader.cpp` adds each joint's `visual_mesh`, read by
  `interface/mesh_loader.hpp`, and stores its index in the joint's
  `visual_shape` field as `MeshCode(index)` (`visual_shape.hpp`).
- `domain/sensing/camera.hpp` draws from it: the library's meshes follow the
  four unit shapes in the list it hands `util::gl::Render`.
- `src/util/gl/gpu_egl.cpp` uploads a mesh once, keyed by its vertices'
  address.

## Invariants

- It only grows. A mesh never moves or changes once added, so an index in a
  running sim and an address in the GPU's cache both stay good.
- `Add` publishes a mesh by its size, released after the mesh is written, so
  a camera on another thread never sees half of one.
- The same mesh from the same source is stored once: reloading a scene adds
  nothing.

## Pitfalls

- Meshes are never freed. A process loading ever-changing files fills
  `kCapacity`, and the loader then refuses the scene.
- A mesh isn't shifted by its half-height, as unit shapes are: it's drawn
  where it was modeled.
- It's drawing only. Collision still uses the joint's swept box.

## When changing it

- `camera.hpp`'s `MeshTable` is sized by `kCapacity`.
- `tests/domain_geometry_mesh_library.cpp`, and the camera's and archetype
  loader's tests.
