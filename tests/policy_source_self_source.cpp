// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::source::SelfSource: a pass whose op reads only its own row.
#include <gtest/gtest.h>

#include <cstddef>

#include "policy/source/self_source.hpp"

using achilles::policy::source::SelfSource;

// A group's source is the group itself, whatever the stride: a linear pass
// reads its own rows, never another's.
TEST(SelfSource, IsTheGroupItself) {
  EXPECT_EQ((SelfSource::Of<1>(std::size_t{8}, 5)), 5U);
  EXPECT_EQ((SelfSource::Of<4>(std::size_t{8}, 1)), 1U);
  EXPECT_TRUE(SelfSource::kBatchable);
}
