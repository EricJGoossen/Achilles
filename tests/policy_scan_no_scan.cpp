// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::scan::NoScan: one call per group, passing the group and its
// source through untouched.
#include <gtest/gtest.h>

#include <cstddef>
#include <utility>
#include <vector>

#include "policy/scan/no_scan.hpp"

using achilles::policy::scan::NoScan;

// Exactly one call, with the group and source as given and the scene ignored:
// a pass with no scan must run its op once per group, never per scene row.
TEST(NoScan, CallsOnceWithTheGroupAndItsSource) {
  std::vector<std::pair<std::size_t, std::size_t>> calls;
  NoScan::Visit<4>(
      [&](std::size_t group, std::size_t source) {
        calls.emplace_back(group, source);
      },
      std::size_t{16},
      3,
      std::size_t{1},
      std::size_t{99}
  );
  ASSERT_EQ(calls.size(), 1U);
  EXPECT_EQ(calls[0].first, 3U);
  EXPECT_EQ(calls[0].second, 1U);
}

// It batches: the traversal may hand it a whole lane group.
TEST(NoScan, IsBatchable) { EXPECT_TRUE(NoScan::kBatchable); }
