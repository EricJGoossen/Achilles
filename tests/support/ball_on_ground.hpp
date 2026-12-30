// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A ball on a vertical slide over a welded ground slab, the example scenes'
// collision layout in miniature: a welded root carrying the ground and the
// ball as siblings, so their pair isn't skipped as parent/child, and
// collision groups pairing exactly those two. Shared by the collision
// pipeline's step tests.

#pragma once

#include <string>

#include "registered_sim.hpp"
#include "temp_dir.hpp"

namespace achilles::test_support {

// The ball's mass, kg.
inline constexpr float kBallMass = 2.0F;

// A welded joint's .arow lines, `y` up its parent, with `collision`'s fields.
//
// name: the joint's name.
// parent: its parent, or empty for the root.
// y: its offset up its parent, in m.
// collision: its collision field lines (CollisionFields).
// Returns: the lines.
// Example: WeldedJoint("ground", "world", -0.1F, CollisionFields(...))
inline std::string WeldedJoint(
    const std::string& name,
    const std::string& parent,
    float y,
    const std::string& collision
) {
  std::string out = "  - name: " + name + "\n";
  if (!parent.empty()) {
    out += "    parent: " + parent + "\n";
  }
  out +=
      "    fields:\n"
      "      joint_subspace: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,"
      "0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]\n"
      "      joint_activation_mask: [0]\n"
      "      fixed_joint_transform: [0," +
      std::to_string(y) +
      ",0, 1,0,0,0]\n"
      "      rigid_body_inertia: [1, 0,0,0, 0.1,0.1,0.1, 0,0,0]\n"
      "      joint_position: [0,0,0, 1,0,0,0]\n" +
      collision;
  return out;
}

// The collision fields every joint declares (LoadArchetypes takes an
// archetype's field list from its first joint, so all three must).
//
// extents: the box's half-extents, as a .arow list.
// radius: the sweep radius, in m.
// group: its collision group bits.
// mask: the groups it collides with.
// Returns: the lines.
// Example: CollisionFields("[1, 0.1, 1]", 0.0F, 1, 2)
inline std::string CollisionFields(
    const std::string& extents, float radius, int group, int mask
) {
  return "      collision_pose: [0,0,0, 1,0,0,0]\n"
         "      collision_extents: " +
         extents + "\n      collision_radius: [" + std::to_string(radius) +
         "]\n      collision_group: [" + std::to_string(group) +
         "]\n      collision_mask: [" + std::to_string(mask) + "]\n";
}

// Slide along y (subspace entry (4, 0)), 2 kg, a sphere of radius 0.1 in
// collision group 2 (colliding with group 1, the ground). `x` places its
// slide sideways; `extra` is any further field lines.
//
// y: its height on the slide, in m.
// name: the joint's name.
// x: the slide's sideways offset, in m.
// mass: in kg.
// group: its collision group bits.
// mask: the groups it collides with.
// extra: further field lines.
// Returns: the lines.
// Example: BallJoint(0.09F)
inline std::string BallJoint(
    float y,
    const std::string& name = "ball",
    float x = 0.0F,
    float mass = kBallMass,
    int group = 2,
    int mask = 1,
    const std::string& extra = ""
) {
  return "  - name: " + name +
         "\n"
         "    parent: world\n"
         "    fields:\n"
         "      joint_subspace: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,"
         "0,0,1,0,0,0,0,0,0,0,0,0,0,0]\n"
         "      joint_activation_mask: [1]\n"
         "      fixed_joint_transform: [" +
         std::to_string(x) +
         ",0,0, 1,0,0,0]\n"
         "      rigid_body_inertia: [" +
         std::to_string(mass) +
         ", 0,0,0, 0.01,0.01,0.01, 0,0,0]\n"
         "      joint_position: [0," +
         std::to_string(y) + ",0, 1,0,0,0]\n" +
         CollisionFields("[0, 0, 0]", 0.1F, group, mask) + extra;
}

// The ball at height `ball_y` over a ground slab whose top face is y = 0.
//
// dir: where the scene file is written.
// ball_y: the ball's height, in m; under 0.1 it's into the ground.
// Returns: the built sim.
// Example: RegisteredSim sim = MakeBallOnGround(dir, 0.09F);
inline RegisteredSim MakeBallOnGround(const TempDir& dir, float ball_y) {
  // The slab's frame sits 0.1 down, its box 0.1 thick: top face at y = 0.
  // The root is in no collision group at all.
  return MakeRegisteredSim(
      dir,
      WeldedJoint("world", "", 0.0F, CollisionFields("[0, 0, 0]", 0.0F, 0, 0)) +
          WeldedJoint(
              "ground",
              "world",
              -0.1F,
              CollisionFields("[1, 0.1, 1]", 0.0F, 1, 2)
          ) +
          BallJoint(ball_y)
  );
}

}  // namespace achilles::test_support
