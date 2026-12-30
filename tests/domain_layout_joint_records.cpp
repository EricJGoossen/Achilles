// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/domain/layout/joint_records.hpp.
#include <gtest/gtest.h>

#include "domain/layout/joint_records.hpp"

using achilles::domain::layout::JointField;

namespace {

// One field with 3 leaves per joint, for two instances of a two-joint
// archetype -- every value distinct, so no index is right by coincidence.
JointField MakeTransformField() {
  return JointField{
      "transform",
      3,
      // instance 0: joint0=[0,1,2] joint1=[3,4,5]
      // instance 1: joint0=[6,7,8] joint1=[9,10,11]
      {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}
  };
}

}  // namespace

// Instance-major, then joint-major, then leaf-minor -- SimAllocator's
// Populate pass relies on exactly this indexing to write archetype data
// into the right sorted row.
TEST(JointFieldAt, IndexesInstanceMajorJointMajorLeafMinor) {
  const JointField field = MakeTransformField();

  EXPECT_DOUBLE_EQ(field.At(0, 0, 0, 2), 0.0);
  EXPECT_DOUBLE_EQ(field.At(0, 1, 2, 2), 5.0);
  EXPECT_DOUBLE_EQ(field.At(1, 0, 0, 2), 6.0);
  EXPECT_DOUBLE_EQ(field.At(1, 1, 2, 2), 11.0);
}

// Proves the assert in JointFieldAt actually fires for a genuine
// out-of-range access, not just that the formula happens to look right.
TEST(JointFieldAt, DiesOnOutOfRangeIndex) {
  const JointField field = MakeTransformField();

  EXPECT_DEATH(field.At(5, 5, 5, 2), "out of range");
}
