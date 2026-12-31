// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/interface/archetype_loader.hpp.
#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/geometry/mesh_library.hpp"
#include "domain/geometry/visual_shape.hpp"
#include "domain/layout/joint_records.hpp"
#include "interface/archetype_loader.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::archetype::Archetype;
using achilles::domain::archetype::ArchetypeSet;
using achilles::domain::geometry::MeshIndexOf;
using achilles::domain::geometry::MeshLibrary;
using achilles::domain::geometry::ShapeOf;
using achilles::domain::geometry::VisualShape;
using achilles::interface::ArchetypeLoadError;
using achilles::interface::LoadArchetypes;
using achilles::test_support::TempDir;

namespace {

const Archetype& FindByName(
    const std::vector<Archetype>& archetypes, std::string_view name
) {
  for (const Archetype& archetype : archetypes) {
    if (archetype.name == name) {
      return archetype;
    }
  }
  ADD_FAILURE() << "no archetype named " << name;
  return archetypes.front();
}

}  // namespace

// The smallest valid file: one root, one joint, one field read flat.
TEST(LoadArchetypes, SingleRootArchetypeWithFlatFieldValues) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: mount
    fields:
      subspace: [0, 0, 1, 0, 0, 0]
)");

  std::vector<Archetype> archetypes = LoadArchetypes(file);

  ASSERT_EQ(archetypes.size(), 1U);
  const Archetype& base = archetypes.front();
  EXPECT_EQ(base.name, "base");
  EXPECT_TRUE(base.is_root_archetype);
  EXPECT_EQ(base.tree_structure.size(), 1U);
  EXPECT_EQ(base.root_parents.size(), 1U);

  const auto* subspace = ArchetypeSet::FindField(base, "subspace");
  ASSERT_NE(subspace, nullptr);
  EXPECT_EQ(subspace->scalars_per_leaf, 6U);
  EXPECT_DOUBLE_EQ(subspace->At(0, 0, 2, 1), 1.0);
}

// A joint's parent is found by name within its archetype.
TEST(LoadArchetypes, TwoJointLocalTreeResolvesParentByName) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: arm
joints:
  - name: shoulder
    fields: { x: [1] }
  - name: elbow
    parent: shoulder
    fields: { x: [2] }
)");

  std::vector<Archetype> archetypes = LoadArchetypes(file);

  ASSERT_EQ(archetypes.size(), 1U);
  const auto& tree = archetypes.front();
  ASSERT_EQ(tree.tree_structure.size(), 2U);
  EXPECT_EQ(tree.tree_structure[0], achilles::domain::layout::kNoParent);
  EXPECT_EQ(tree.tree_structure[1], 0U);
}

// Joints keep their .arow names, at the same local index their parent links
// use -- what lets an actuator be attached by name after loading
// (domain::archetype::ArchetypeSet::RowOf).
TEST(LoadArchetypes, KeepsJointNamesAtTheirLocalIndex) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: arm
joints:
  - name: shoulder
    fields: { x: [1] }
  - name: elbow
    parent: shoulder
    fields: { x: [2] }
)");

  std::vector<Archetype> archetypes = LoadArchetypes(file);

  ASSERT_EQ(archetypes.size(), 1U);
  EXPECT_EQ(ArchetypeSet::JointIndex(archetypes.front(), "shoulder"), 0U);
  EXPECT_EQ(ArchetypeSet::JointIndex(archetypes.front(), "elbow"), 1U);
  EXPECT_FALSE(ArchetypeSet::JointIndex(archetypes.front(), "wrist").has_value()
  );
}

// A field value can be an arbitrarily nested mapping/sequence of scalars
// (here: a mapping of two sequences) -- every leaf gets appended in
// encounter order, generically, with no per-field-name knowledge.
TEST(LoadArchetypes, FlattensNestedMappingFieldValuesInEncounterOrder) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: mount
    fields:
      transform: {translation: [1, 2, 3], rotation: [4, 5, 6, 7]}
)");

  std::vector<Archetype> archetypes = LoadArchetypes(file);
  const auto* transform =
      ArchetypeSet::FindField(archetypes.front(), "transform");
  ASSERT_NE(transform, nullptr);
  EXPECT_EQ(transform->scalars_per_leaf, 7U);
  for (std::size_t leaf = 0; leaf < 7; ++leaf) {
    EXPECT_DOUBLE_EQ(
        transform->At(0, 0, leaf, 1), static_cast<double>(leaf + 1)
    );
  }
}

// true and false in a field read as 1 and 0, as masks are written.
TEST(LoadArchetypes, ParsesBooleanFieldValuesAsOneAndZero) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: mount
    fields:
      mask: [true, false, true]
)");

  std::vector<Archetype> archetypes = LoadArchetypes(file);
  const auto* mask = ArchetypeSet::FindField(archetypes.front(), "mask");
  ASSERT_NE(mask, nullptr);
  EXPECT_DOUBLE_EQ(mask->At(0, 0, 0, 1), 1.0);
  EXPECT_DOUBLE_EQ(mask->At(0, 0, 1, 1), 0.0);
  EXPECT_DOUBLE_EQ(mask->At(0, 0, 2, 1), 1.0);
}

// per_copy gives copy i its own value, while a field written plainly is
// still shared by every copy -- on the same joint, in the same archetype.
TEST(LoadArchetypes, PerCopyFieldGivesEachCopyItsOwnValue) {
  TempDir dir;
  dir.Write("world.arow", R"(
archetype: world
joints:
  - name: origin
    fields: { x: [0, 0], y: [0] }
)");
  auto root = dir.Write("roller.arow", R"(
archetype: roller
copies: 3
includes: [world.arow]
attach: {archetype: world, joint: origin}
joints:
  - name: spin
    fields:
      x: {per_copy: [[1, 2], [3, 4], [5, 6]]}
      y: [7]
)");

  std::vector<Archetype> archetypes = LoadArchetypes(root);
  const Archetype& roller = FindByName(archetypes, "roller");

  const auto* x = ArchetypeSet::FindField(roller, "x");
  ASSERT_NE(x, nullptr);
  EXPECT_EQ(x->scalars_per_leaf, 2U);
  for (std::size_t copy = 0; copy < 3; ++copy) {
    EXPECT_DOUBLE_EQ(x->At(copy, 0, 0, 1), (2.0 * copy) + 1.0);
    EXPECT_DOUBLE_EQ(x->At(copy, 0, 1, 1), (2.0 * copy) + 2.0);
  }
  const auto* y = ArchetypeSet::FindField(roller, "y");
  ASSERT_NE(y, nullptr);
  for (std::size_t copy = 0; copy < 3; ++copy) {
    EXPECT_DOUBLE_EQ(y->At(copy, 0, 0, 1), 7.0);
  }
}

// A per_copy list that doesn't give exactly one value per copy is an error,
// not a silent repeat or truncation.
TEST(LoadArchetypes, ThrowsWhenPerCopyCountDiffersFromCopies) {
  TempDir dir;
  dir.Write("world.arow", R"(
archetype: world
joints:
  - name: origin
    fields: { x: [0] }
)");
  auto root = dir.Write("roller.arow", R"(
archetype: roller
copies: 3
includes: [world.arow]
attach: {archetype: world, joint: origin}
joints:
  - name: spin
    fields:
      x: {per_copy: [[1], [2]]}
)");

  try {
    LoadArchetypes(root);
    FAIL() << "expected ArchetypeLoadError";
  } catch (const ArchetypeLoadError& e) {
    EXPECT_NE(std::string(e.what()).find("per_copy"), std::string::npos);
  }
}

// Every copy's per_copy value must have the field's one leaf count.
TEST(LoadArchetypes, ThrowsWhenPerCopyLeafCountsDiffer) {
  TempDir dir;
  dir.Write("world.arow", R"(
archetype: world
joints:
  - name: origin
    fields: { x: [0] }
)");
  auto root = dir.Write("roller.arow", R"(
archetype: roller
copies: 2
includes: [world.arow]
attach: {archetype: world, joint: origin}
joints:
  - name: spin
    fields:
      x: {per_copy: [[1], [2, 3]]}
)");

  EXPECT_THROW(LoadArchetypes(root), ArchetypeLoadError);
}

// The chassis (root, 1 copy) is pulled in via `includes`; every one of the
// 4 wheel copies attaches to that single chassis instance's own "axle"
// joint -- the "target has exactly 1 copy, broadcast to every child
// instance" rule.
TEST(LoadArchetypes, RecursiveIncludeAndBroadcastAttachToSingleParentInstance) {
  TempDir dir;
  dir.Write("chassis.arow", R"(
archetype: chassis
joints:
  - name: axle
    fields: { x: [0] }
)");
  auto root = dir.Write("wheel.arow", R"(
archetype: wheel
copies: 4
includes: [chassis.arow]
attach: {archetype: chassis, joint: axle}
joints:
  - name: hub
    fields: { x: [0] }
)");

  std::vector<Archetype> archetypes = LoadArchetypes(root);

  ASSERT_EQ(archetypes.size(), 2U);
  // Root (chassis) must come first -- InstanceOffsets/DecodeInstance
  // (src/policy/ordering/base_ordering.cpp) number global instances in
  // `archetypes` order.
  EXPECT_EQ(archetypes[0].name, "chassis");
  EXPECT_EQ(archetypes[1].name, "wheel");

  const Archetype& wheel = FindByName(archetypes, "wheel");
  EXPECT_EQ(wheel.root_parents.size(), 4U);
  const auto& tree = wheel;
  ASSERT_EQ(tree.root_parents.size(), 4U);
  for (const auto& parent : tree.root_parents) {
    EXPECT_EQ(parent.instance_index, 0U);  // chassis's one instance
    EXPECT_EQ(parent.joint_index, 0U);     // "axle", chassis's only joint
  }
}

// Both segment and wheel (neither the root) declare 3 copies -- attach
// must pair instance i of the child with instance i of the parent, not
// broadcast. segment's own root_parents (attaching to the 1-copy root)
// exercise the broadcast rule at the same time.
TEST(LoadArchetypes, OneToOneAttachWhenCopiesMatch) {
  TempDir dir;
  dir.Write("world.arow", R"(
archetype: world
joints:
  - name: origin
    fields: { x: [0] }
)");
  dir.Write("segment.arow", R"(
archetype: segment
copies: 3
includes: [world.arow]
attach: {archetype: world, joint: origin}
joints:
  - name: axle
    fields: { x: [0] }
)");
  auto root = dir.Write("wheel.arow", R"(
archetype: wheel
copies: 3
includes: [segment.arow]
attach: {archetype: segment, joint: axle}
joints:
  - name: hub
    fields: { x: [0] }
)");

  std::vector<Archetype> archetypes = LoadArchetypes(root);
  const Archetype& segment = FindByName(archetypes, "segment");
  std::size_t segment_offset = 1;  // world's single instance comes first
  const auto& segment_tree = segment;
  ASSERT_EQ(segment_tree.root_parents.size(), 3U);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(
        segment_tree.root_parents[i].instance_index, 0U
    );  // world's one instance
  }

  const Archetype& wheel = FindByName(archetypes, "wheel");
  const auto& wheel_tree = wheel;
  ASSERT_EQ(wheel_tree.root_parents.size(), 3U);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(wheel_tree.root_parents[i].instance_index, segment_offset + i);
  }
}

// A file declaring no archetype, sensor or actuator is a load error.
TEST(LoadArchetypes, ThrowsWhenArchetypeKeyIsMissing) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
joints:
  - name: mount
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// Every archetype attached to another leaves no root to build from.
TEST(LoadArchetypes, ThrowsWhenNoArchetypeIsRoot) {
  TempDir dir;
  dir.Write("a.arow", R"(
archetype: a
includes: [b.arow]
attach: {archetype: b, joint: mount}
joints:
  - name: mount
    fields: { x: [0] }
)");
  auto root = dir.Write("b.arow", R"(
archetype: b
attach: {archetype: a, joint: mount}
joints:
  - name: mount
    fields: { x: [0] }
)");

  try {
    LoadArchetypes(root);
    FAIL() << "expected ArchetypeLoadError";
  } catch (const ArchetypeLoadError& e) {
    EXPECT_NE(std::string(e.what()).find("root"), std::string::npos);
  }
}

// Two unattached archetypes make two roots: ambiguous.
TEST(LoadArchetypes, ThrowsWhenMoreThanOneArchetypeIsRoot) {
  TempDir dir;
  dir.Write("a.arow", R"(
archetype: a
joints:
  - name: mount
    fields: { x: [0] }
)");
  auto root = dir.Write("b.arow", R"(
archetype: b
includes: [a.arow]
joints:
  - name: mount
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(root), ArchetypeLoadError);
}

// Attaching to an archetype no file declared is a load error.
TEST(LoadArchetypes, ThrowsWhenAttachTargetWasNeverDeclared) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: wheel
attach: {archetype: chassis, joint: axle}
joints:
  - name: hub
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// Attaching to a joint its target doesn't have is a load error.
TEST(LoadArchetypes, ThrowsWhenAttachTargetJointNameIsUnknown) {
  TempDir dir;
  dir.Write("chassis.arow", R"(
archetype: chassis
joints:
  - name: axle
    fields: { x: [0] }
)");
  auto root = dir.Write("wheel.arow", R"(
archetype: wheel
includes: [chassis.arow]
attach: {archetype: chassis, joint: does_not_exist}
joints:
  - name: hub
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(root), ArchetypeLoadError);
}

// A copy count that can't pair one-to-one with its target's is refused.
TEST(LoadArchetypes, ThrowsWhenCopiesNeitherMatchNorTargetIsSingle) {
  TempDir dir;
  dir.Write("world.arow", R"(
archetype: world
joints:
  - name: origin
    fields: { x: [0] }
)");
  dir.Write("chassis.arow", R"(
archetype: chassis
copies: 2
includes: [world.arow]
attach: {archetype: world, joint: origin}
joints:
  - name: axle
    fields: { x: [0] }
)");
  auto root = dir.Write("wheel.arow", R"(
archetype: wheel
copies: 3
includes: [chassis.arow]
attach: {archetype: chassis, joint: axle}
joints:
  - name: hub
    fields: { x: [0] }
)");

  try {
    LoadArchetypes(root);
    FAIL() << "expected ArchetypeLoadError";
  } catch (const ArchetypeLoadError& e) {
    EXPECT_NE(std::string(e.what()).find("copies"), std::string::npos);
  }
}

// The root is a single thing; copies of it are refused.
TEST(LoadArchetypes, ThrowsWhenRootArchetypeHasMoreThanOneCopy) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
copies: 2
joints:
  - name: mount
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// A joint naming a parent that doesn't exist is a load error.
TEST(LoadArchetypes, ThrowsWhenJointParentNameIsUnknown) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: mount
    parent: does_not_exist
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// Joints parenting each other in a loop leave no root joint.
TEST(LoadArchetypes, ThrowsWhenNoJointIsLocalRoot) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: a
    parent: b
    fields: { x: [0] }
  - name: b
    parent: a
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// A field on some joints but not others has no value for the rest.
TEST(LoadArchetypes, ThrowsWhenFieldIsPartiallyDeclaredAcrossJoints) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: a
    fields: { x: [0] }
  - name: b
    parent: a
    fields: {}
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// The same, the other way round: a field the first joint lacks still has to
// be on every joint, never dropped from all of them.
TEST(LoadArchetypes, ThrowsWhenFieldIsMissingOnlyFromTheFirstJoint) {
  TempDir dir;
  auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: a
    fields: {}
  - name: b
    parent: a
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(file), ArchetypeLoadError);
}

// Files including each other would recurse forever.
TEST(LoadArchetypes, ThrowsOnIncludeCycle) {
  TempDir dir;
  dir.Write("a.arow", R"(
archetype: a
includes: [b.arow]
joints:
  - name: mount
    fields: { x: [0] }
)");
  auto root = dir.Write("b.arow", R"(
archetype: b
includes: [a.arow]
attach: {archetype: a, joint: mount}
joints:
  - name: mount
    fields: { x: [0] }
)");

  EXPECT_THROW(LoadArchetypes(root), ArchetypeLoadError);
}

// A missing root file is a load error, not a crash.
TEST(LoadArchetypes, ThrowsOnMissingFile) {
  EXPECT_THROW(
      LoadArchetypes(std::filesystem::path("/nonexistent/path/root.arow")),
      ArchetypeLoadError
  );
}

// A visual_mesh becomes the visual_shape code of the mesh it names, found
// next to the .arow.
TEST(LoadArchetypes, LoadsAVisualMeshAsItsShapeCode) {
  TempDir dir;
  dir.Write("part.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
  const auto file = dir.Write("root.arow", R"(
archetype: base
joints:
  - name: mount
    visual_mesh: part.obj
    fields:
      visual_extents: [1, 1, 1]
)");
  const std::vector<Archetype> archetypes = LoadArchetypes(file);
  const auto* shape =
      ArchetypeSet::FindField(archetypes.front(), "visual_shape");
  ASSERT_NE(shape, nullptr);
  const auto code = static_cast<float>(shape->At(0, 0, 0, 1));
  ASSERT_EQ(ShapeOf(code), VisualShape::kMesh);
  EXPECT_EQ(MeshLibrary::Get().At(MeshIndexOf(code)).indices.size(), 3U);
}

// A mesh that can't load, that fights a visual_shape, or that has no scale
// is an error, not an invisible body.
TEST(LoadArchetypes, ThrowsForAVisualMeshItCantDraw) {
  TempDir dir;
  dir.Write("part.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
  const auto load = [&dir](const std::string& mesh, const std::string& fields) {
    return LoadArchetypes(dir.Write(
        "root.arow",
        "archetype: base\njoints:\n  - name: mount\n    visual_mesh: " + mesh +
            "\n    fields: {" + fields + "}\n"
    ));
  };
  EXPECT_THROW(
      load("missing.obj", "visual_extents: [1, 1, 1]"), ArchetypeLoadError
  );
  EXPECT_THROW(
      load("part.obj", "visual_extents: [1, 1, 1], visual_shape: [1]"),
      ArchetypeLoadError
  );
  EXPECT_THROW(load("part.obj", "position: [0]"), ArchetypeLoadError);
}
