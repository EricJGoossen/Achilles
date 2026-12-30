// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::gl::LoadGLFunctions: every entry point resolved from the
// driver once a context is current. Needs the GPU.
#include <gtest/gtest.h>

#include "util/gl/gl.hpp"
#include "util/gl/gpu.hpp"

using achilles::util::gl::g_functions;
using achilles::util::gl::LoadGLFunctions;
using achilles::util::gl::WhyUnavailable;

// With a context current (the camera GPU's), every entry point loads, and a
// second call is a no-op.
TEST(LoadGLFunctions, ResolvesEveryEntryPointOnce) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  EXPECT_FALSE(LoadGLFunctions().has_value());
  EXPECT_NE(g_functions.gen_vertex_arrays, nullptr);
  EXPECT_NE(g_functions.create_program, nullptr);
  EXPECT_FALSE(LoadGLFunctions().has_value());
}
