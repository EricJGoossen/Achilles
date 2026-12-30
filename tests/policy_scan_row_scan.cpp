// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::scan::RowScan: a scanning pass's one call per real row of
// the scene, skipping padding, and its no-scene overload.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <tuple>
#include <vector>

#include "domain/layout/joint_layout.hpp"
#include "domain/layout/joint_records.hpp"
#include "policy/scan/row_scan.hpp"

using achilles::domain::layout::JointLayout;
using achilles::domain::layout::JointRef;
using achilles::domain::layout::kNoParent;
using achilles::policy::scan::RowScan;

namespace {

// Two real rows and one padding row between them.
const std::array<std::size_t, 2> kOffsets = {0, 2};
const std::array<std::size_t, 2> kSorted = {0, 2};
const std::array<JointRef, 3> kJoints = {
    JointRef{0, 0}, JointRef{kNoParent, 0}, JointRef{0, 1}
};

}  // namespace

// One call per real scene row, in order, padding skipped: an attachment must
// observe every body exactly once, and never a padding row's garbage.
TEST(RowScan, CallsOncePerRealSceneRowSkippingPadding) {
  const JointLayout scene(kOffsets, kSorted, kJoints);
  std::vector<std::tuple<std::size_t, std::size_t, std::size_t>> calls;
  RowScan::Visit<1>(
      [&](std::size_t group, std::size_t source, std::size_t row) {
        calls.emplace_back(group, source, row);
      },
      std::size_t{4},
      2,
      std::size_t{5},
      scene
  );
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0], std::make_tuple(2U, 5U, 0U));
  EXPECT_EQ(calls[1], std::make_tuple(2U, 5U, 2U));
}

// Without a scene there's nothing to scan: no call (testing.md 9.2, both
// overloads).
TEST(RowScan, WithoutASceneCallsNothing) {
  int calls = 0;
  RowScan::Visit<1>([&](auto...) { ++calls; }, std::size_t{4}, 0, 0);
  EXPECT_EQ(calls, 0);
}

// Work only when the scene has rows: a scanning pass over an empty scene is
// skipped whole.
TEST(RowScan, HasWorkOnlyWithASceneOfRows) {
  const JointLayout scene(kOffsets, kSorted, kJoints);
  EXPECT_TRUE(RowScan::HasWork(scene));
  EXPECT_FALSE(RowScan::HasWork());
  EXPECT_FALSE(RowScan::kBatchable);
}
