// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/domain/archetype/archetype.hpp.
#include <gtest/gtest.h>

#include <cstddef>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_records.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::layout::JointField;
using achilles::domain::layout::JointRef;

namespace {

// A two-joint chain (joint 1's parent is joint 0), two instances, one
// field ("transform") with 3 leaves per joint -- enough to exercise
// instance-major/joint-major/leaf-minor indexing without it being
// coincidentally symmetric (every value below is distinct).
Archetype MakeTwoJointArchetype() {
  std::vector<std::size_t> tree_structure = {
      achilles::domain::layout::kNoParent, 0
  };
  std::vector<JointRef> root_parents = {JointRef{0, 0}, JointRef{1, 0}};
  std::vector<JointField> fields;
  fields.push_back(JointField{
      "transform",
      3,
      // instance 0: joint0=[0,1,2] joint1=[3,4,5]
      // instance 1: joint0=[6,7,8] joint1=[9,10,11]
      {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}
  });
  return {
      "body",
      std::move(tree_structure),
      std::move(root_parents),
      true,
      std::move(fields)
  };
}

}  // namespace

// An archetype keeps its name, tree, copies and root flag as given.
TEST(ArchetypeAccessors, BasicShape) {
  Archetype archetype = MakeTwoJointArchetype();

  EXPECT_EQ(archetype.name, "body");
  EXPECT_EQ(archetype.tree_structure.size(), 2U);
  EXPECT_EQ(archetype.root_parents.size(), 2U);
  EXPECT_TRUE(archetype.is_root_archetype);
}

// The archetype must hold exactly what the archetype was built from
// -- SimAllocator hands it straight to Ordering::Build.
TEST(ArchetypeAccessors, TreeStructureBorrowsOwnStorage) {
  Archetype archetype = MakeTwoJointArchetype();
  const Archetype& tree = archetype;

  EXPECT_TRUE(tree.is_root_archetype);
  ASSERT_EQ(tree.tree_structure.size(), 2U);
  EXPECT_EQ(tree.tree_structure[0], achilles::domain::layout::kNoParent);
  EXPECT_EQ(tree.tree_structure[1], 0U);
  ASSERT_EQ(tree.root_parents.size(), 2U);
  EXPECT_EQ(tree.root_parents[1].instance_index, 1U);
}

// Proves the constructor's shape check fires: a name list that doesn't line
// up with the tree would silently map names onto the wrong joints.
TEST(ArchetypeJointNames, DiesWhenNamesDoNotCoverEveryJoint) {
  EXPECT_DEATH(
      Archetype(
          "short",
          {achilles::domain::layout::kNoParent, 0},
          {JointRef{0, 0}},
          true,
          {},
          {"only_one"}
      ),
      "must name every joint"
  );
}
