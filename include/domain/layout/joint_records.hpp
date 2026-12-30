// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Per-joint addressing and data as loaded: `JointAddress`, `JointRef`,
// `JointField`, `JointAttachment`.

#pragma once

#include <cassert>
#include <cstddef>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace achilles::domain::layout {

// The leaf nodes of an archetype, as the loader assembles them: what a scene
// says about its joints, one value at a time.

// Marks a root joint in tree_structure.
inline constexpr std::size_t kNoParent =
    std::numeric_limits<std::size_t>::max();

// One joint of one instance of one archetype, by the names the .arow files
// use: how a caller names a joint. ArchetypeSet::RowOf turns it into a row.
// Example: JointAddress{"arm", "elbow", 2}
struct JointAddress {
  std::string archetype;     // the archetype's name
  std::string joint;         // the joint's name in it
  std::size_t instance = 0;  // which of the archetype's copies, from 0
};

// One joint of one instance, by number rather than by name.
// Example: JointRef{.instance_index = 3, .joint_index = 0}
struct JointRef {
  std::size_t instance_index;  // every archetype's instances, end to end
  std::size_t joint_index;     // the joint, local to its archetype
};

// One named field's data for one archetype, as the .arow gave it
// (interface/archetype_loader.hpp). Its name is matched to an algorithm's
// field kName only when SimAllocator binds the archetype. Its leaves follow
// the field's Assembler order -- a Transform is translation x, y, z, then
// rotation w, x, y, z -- which whatever builds it must match.
// Example: JointField{"joint_velocity", 6, {0, 0, 1, 0, 0, 0}}
struct JointField {
  std::string name;                  // the field's kName
  std::size_t scalars_per_leaf = 0;  // its Assembler's kNumFields
  // Instance-major, then joint, then leaf: (i, j, l) at
  // (i * joint_count + j) * scalars_per_leaf + l.
  std::vector<double> values;

  // One value of the field.
  //
  // instance: the archetype's instance.
  // joint: the joint, local to the archetype.
  // leaf: the leaf, in Assembler order.
  // joint_count: the archetype's joints.
  // Returns: that leaf's value.
  // Requires: the index lies inside `values`.
  // Example: double x = field.At(0, 2, 0, joints);
  double At(
      std::size_t instance,
      std::size_t joint,
      std::size_t leaf,
      std::size_t joint_count
  ) const {
    std::size_t index =
        (instance * joint_count + joint) * scalars_per_leaf + leaf;
    assert(index < values.size() && "JointField::At: index out of range.");
    return values[index];
  }
};

// Something an archetype carries on one of its joints that isn't a joint
// itself -- a sensor or an actuator, say: every instance of the archetype gets
// one, linked to that instance's copy of `joint`. `list` names which list it
// belongs to; an ordering planning that list (policy::ordering::ListOrdering)
// gives each one a row. `name` is what it goes by, and `config` is its own
// settings as named lists of numbers, the same shape a joint's fields take --
// read by whatever the list's entries are. What an entry *is* stays out of
// here: the archetype only records names and numbers, so new kinds never change
// this type.
// Example: JointAttachment{"encoder", 1, "elbow_encoder", {}, "sensor"}
struct JointAttachment {
  std::string list;       // its kind's kListName
  std::size_t joint = 0;  // the joint it's on, local to the archetype
  std::string name;       // what it goes by
  std::vector<std::pair<std::string, std::vector<double>>> config;  // settings
  // What its file declared it as: "sensor" or "actuator". Its kind has to
  // agree (DeclaredAs).
  std::string key;

  // Whether its file declared it as `expected`: a `sensor:` file naming an
  // actuator's kind, or the reverse, isn't.
  //
  // expected: "sensor" or "actuator".
  // Returns: whether it matches.
  // Example: if (!attachment.DeclaredAs("sensor")) { throw ...; }
  bool DeclaredAs(std::string_view expected) const { return key == expected; }
};

}  // namespace achilles::domain::layout
