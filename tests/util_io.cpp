// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::Warning: a warning printed to stderr, the way a fallback
// tells the user what it fell back from.
#include <gtest/gtest.h>

#include <string>

#include "util/io.hpp"

using achilles::util::Warning;

// The message, and the error after it when given, on one tagged line; false
// back, so a fallback can return its result directly.
TEST(Warning, PrintsATaggedLineAndReturnsFalse) {
  testing::internal::CaptureStderr();
  EXPECT_FALSE(Warning("sim config: bad file"));
  EXPECT_FALSE(Warning("sim config", "not found"));
  const std::string printed = testing::internal::GetCapturedStderr();
  EXPECT_EQ(
      printed,
      "[WARNING] sim config: bad file\n[WARNING] sim config: not found\n"
  );
}
