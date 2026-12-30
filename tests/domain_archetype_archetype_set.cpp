// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/domain/archetype/archetype_set.hpp.
#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/layout/joint_records.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::archetype::ArchetypeSet;
using achilles::domain::layout::JointField;
using achilles::domain::layout::JointRef;

namespace {

// A layout whose rows spell out the instance and joint they were asked for.
struct RowNumbers {
  std::size_t ToSorted(std::size_t instance, std::size_t joint) const {
    return (instance * 100) + joint;
  }
};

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

// A named archetype of `copies` instances, each a two-joint chain named
// "a" -> "b" -- no field data, which nothing here reads.
Archetype MakeNamedChain(std::string name, std::size_t copies) {
  return {
      std::move(name),
      {achilles::domain::layout::kNoParent, 0},
      std::vector<JointRef>(copies),
      copies == 1,
      {},
      {"a", "b"}
  };
}

}  // namespace

// SimAllocator finds each field's data by its name.
TEST(ArchetypeFields, FindFieldReturnsMatchByName) {
  Archetype archetype = MakeTwoJointArchetype();

  const JointField* found = ArchetypeSet::FindField(archetype, "transform");
  ASSERT_NE(found, nullptr);
  EXPECT_EQ(found->scalars_per_leaf, 3U);
}

// An absent field is null, so it's left at its zero default.
TEST(ArchetypeFields, FindFieldReturnsNullForUnknownName) {
  Archetype archetype = MakeTwoJointArchetype();

  EXPECT_EQ(ArchetypeSet::FindField(archetype, "does_not_exist"), nullptr);
}

// Every declared field is kept, none duplicated.
TEST(ArchetypeFields, FieldsExposesEveryDeclaredField) {
  Archetype archetype = MakeTwoJointArchetype();

  EXPECT_EQ(archetype.fields.size(), 1U);
}

// JointIndex is the name -> local index lookup RowOf is built on.
TEST(ArchetypeJointNames, JointIndexFindsEachNamedJoint) {
  Archetype chain = MakeNamedChain("chain", 1);
  EXPECT_EQ(ArchetypeSet::JointIndex(chain, "a"), 0U);
  EXPECT_EQ(ArchetypeSet::JointIndex(chain, "b"), 1U);
  EXPECT_FALSE(ArchetypeSet::JointIndex(chain, "c").has_value());
}

// Joint names are optional (a hand-built Archetype, as in most tests, has
// none) -- every lookup is then a miss, not an out-of-range read.
TEST(ArchetypeJointNames, JointIndexMissesOnAnArchetypeBuiltWithoutNames) {
  Archetype unnamed = MakeTwoJointArchetype();
  EXPECT_FALSE(ArchetypeSet::JointIndex(unnamed, "a").has_value());
}

// Instances are numbered end to end across archetypes, in order -- the same
// global numbering JointLayout::ToSorted takes. A later archetype's
// instance 0 is therefore offset by every earlier archetype's copies.
TEST(ArchetypeSetRowOf, NumbersInstancesEndToEndAcrossArchetypes) {
  const ArchetypeSet archetypes(std::vector<Archetype>{
      MakeNamedChain("root", 1), MakeNamedChain("leg", 3)
  });
  EXPECT_EQ(archetypes.RowOf({"root", "b", 0}, RowNumbers{}), 1U);
  EXPECT_EQ(archetypes.RowOf({"leg", "a", 2}, RowNumbers{}), 300U);
}

// User input, so each kind of miss has a reason naming the problem, which
// interface throws on; a valid address has none.
TEST(ArchetypeSetRowOf, WhyInvalidNamesEachKindOfMiss) {
  const ArchetypeSet archetypes(
      std::vector<Archetype>{MakeNamedChain("chain", 2)}
  );
  EXPECT_FALSE(archetypes.WhyInvalid({"chain", "a", 1}).has_value());
  EXPECT_TRUE(archetypes.WhyInvalid({"nope", "a", 0}).has_value());
  EXPECT_TRUE(archetypes.WhyInvalid({"chain", "nope", 0}).has_value());
  EXPECT_TRUE(archetypes.WhyInvalid({"chain", "a", 2}).has_value());
}

// Looking up an address WhyInvalid rejects is a developer bug.
TEST(ArchetypeSetRowOf, DiesOnAnInvalidAddress) {
  const ArchetypeSet archetypes(
      std::vector<Archetype>{MakeNamedChain("chain", 2)}
  );
  EXPECT_DEATH(
      (void)archetypes.RowOf({"chain", "a", 2}, RowNumbers{}),
      "invalid joint address"
  );
}
