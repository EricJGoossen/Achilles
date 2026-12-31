# File formats

Both formats are YAML. All values are SI: meters, kilograms, seconds and
radians. `interface` loads and validates them. A bad `.arow` throws; a bad
`sim_config.yaml` setting falls back to its default with a warning.

## `.arow` files

Each file declares exactly one archetype, one sensor or one actuator. Paths
in `includes` are relative to the including file.

### Archetype

```yaml
archetype: wheeled_robot   # unique across every included file
copies: 1                  # optional, default 1
attach:                    # omitted only on the scene
  archetype: scene
  joint: robot_mount
includes:                  # optional
  - ../actuators/left_front_motor.arow
joints:
  - name: chassis
    parent: null           # null: this archetype's local root
    fields:
      joint_position: {translation: [0, 0.1, 0], rotation: [1, 0, 0, 0]}
```

- Exactly one archetype has no `attach`: the scene. It has one copy.
- The attach graph is a tree, and each archetype's joints form one tree.
- Field names match a field's `kName`.
- A field is given on every joint of an archetype or on none.
- `collision_crown: [R]` makes a joint's capsule (`collision_extents`
  `[0, 0, h]` and `collision_radius` `[r]`) a barrel: its side is an arc of
  radius `R`, at least `r`, instead of straight. An omni wheel's rollers have
  `R` equal to the wheel's radius. 0 keeps the side straight. Only contacts
  see the arc; a lidar sees the capsule.
- A value is a flat list or nested lists and maps of numbers, flattened in
  order. Its leaves follow the field's assembler order. A transform is
  `translation [x, y, z]`, then `rotation [w, x, y, z]`.
- Every copy shares a joint's field value, unless it's written
  `{per_copy: [v_0, v_1, ...]}`: then copy `i` gets `v_i`, and the list has
  exactly `copies` entries of one leaf count. Sibling bodies that differ
  only in their values, like the rollers around a wheel, can then be one
  archetype's copies and share SIMD lanes.
- A joint can give `visual_mesh: part.obj`, next to `fields`, in place of a
  `visual_shape` field: a Wavefront `.obj` in meters, relative to the `.arow`,
  with its materials' `Kd` and `Ke` colors. It needs `visual_extents`, its
  scale. As with a field, every joint of the archetype gives a `visual_mesh`
  or a `visual_shape`, or none does.

### Sensor or actuator

```yaml
sensor: left_front_encoder   # or actuator:; unique across both
kind: encoder                # a registered kind's kListName
attach: {archetype: wheeled_robot, joint: left_front}
config:                      # optional; each a number or list of numbers
  position_resolution: 0.0061359
```

- Every instance of the attached archetype gets one.
- An actuator's `axis` is in its joint's frame.

### Layering

- A scene lives in its example's folder. Shared robots, sensors and
  actuators live in `examples/shared/`.
- A robot includes either both its sensors and its actuators, or neither.
  When it includes neither, the scene includes them.

## `sim_config.yaml`

```yaml
world_base_transform: {translation: [0, 0, 0], rotation: [1, 0, 0, 0]}
base_velocity: {angular: [0, 0, 0], linear: [0, 0, 0]}
base_acceleration: {angular: [0, 0, 0], linear: [0, 9.81, 0]}
contact_solver: {solver: cg, tolerance: 1e-6}
```

- Every key is optional and defaults to zero, or identity for the
  transform. A key given but malformed, or a missing or unreadable file,
  also falls back to its default, printing a warning.
- `base_acceleration` is minus gravity: `[0, 9.81, 0]` is gravity along -y.
- `contact_solver.solver` is `cg` (the default) or `newton`.
  `contact_solver.tolerance` (default `1e-6`) stops the solve once an
  iteration's expected improvement, scaled by `1 / trace(M)`, is below it.
  An unknown solver name keeps the default, with a warning.
