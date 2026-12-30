// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One archetype as read from the user.

#pragma once

#include <cassert>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "domain/layout/joint_records.hpp"

namespace achilles::domain::archetype {

// Everything read from the user about one archetype: its tree shape, every
// field's per-instance, per-joint data, and the attachments each instance
// carries. Built by the .arow loader and consumed by SimAllocator, which fills
// each field's block from the JointField matching its kName. Plain data:
// lookups go through ArchetypeSet. Example: Archetype("arm", {kNoParent, 0},
// root_parents, false, fields);
struct Archetype {
  // An archetype from its parts.
  //
  // name_in: its name, unique across the scene.
  // tree_structure_in: each joint's parent joint, or kNoParent for its root.
  // root_parents_in: per instance, the joint of another archetype its root
  //   attaches to.
  // is_root_archetype_in: whether it's the scene, attached to nothing.
  // fields_in: its field data.
  // joint_names_in: each joint's name, or empty.
  // attachments_in: what each instance carries.
  // Requires: joint names, if given, name every joint, and every attachment's
  //   joint exists.
  // Example: Archetype("scene", {kNoParent}, {JointRef{0, 0}}, true, {});
  Archetype(
      std::string name_in,
      std::vector<std::size_t> tree_structure_in,
      std::vector<layout::JointRef> root_parents_in,
      bool is_root_archetype_in,
      std::vector<layout::JointField> fields_in,
      std::vector<std::string> joint_names_in = {},
      std::vector<layout::JointAttachment> attachments_in = {}
  )
      : name(std::move(name_in)),
        tree_structure(std::move(tree_structure_in)),
        root_parents(std::move(root_parents_in)),
        is_root_archetype(is_root_archetype_in),
        fields(std::move(fields_in)),
        joint_names(std::move(joint_names_in)),
        attachments(std::move(attachments_in)) {
    assert(
        (joint_names.empty() || joint_names.size() == tree_structure.size()) &&
        "Archetype: joint_names, if given, must name every joint."
    );
    for (const layout::JointAttachment& attachment : attachments) {
      assert(
          attachment.joint < tree_structure.size() &&
          "Archetype: an attachment names a joint this archetype doesn't have."
      );
    }
  }

  // Public on purpose: plain data, and the constructor above only checks it.
  std::string name;                         // unique across the scene
  std::vector<std::size_t> tree_structure;  // each joint's parent, or kNoParent
  std::vector<layout::JointRef> root_parents;  // per instance, what it's on
  bool is_root_archetype;                      // whether it's the scene
  std::vector<layout::JointField> fields;      // its field data
  // By local joint index; empty for an Archetype built without joint names.
  std::vector<std::string> joint_names;
  std::vector<layout::JointAttachment> attachments;  // what each copy carries
};

}  // namespace achilles::domain::archetype
