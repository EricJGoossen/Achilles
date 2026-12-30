// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers util::gl::Shader: a compiled, linked program, owned and moved.
// Needs the GPU.
#include <gtest/gtest.h>

#include <array>
#include <utility>

#include "util/gl/gpu.hpp"
#include "util/gl/shader.hpp"

using achilles::util::gl::Shader;
using achilles::util::gl::WhyUnavailable;

namespace {

constexpr const char* kVertex = R"(#version 330 core
layout(location = 0) in vec3 a_pos;
uniform mat4 u_mvp;
void main() { gl_Position = u_mvp * vec4(a_pos, 1.0); }
)";
constexpr const char* kFragment = R"(#version 330 core
out vec4 color;
void main() { color = vec4(1.0); }
)";

}  // namespace

// A valid pair compiles and links; setting a uniform it has, and one it
// doesn't, are both fine; a moved-to shader owns the program.
TEST(Shader, CompilesUsesAndMoves) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  Shader shader(kVertex, kFragment);
  shader.Use();
  const std::array<float, 16> identity = {
      1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1
  };
  shader.SetMat4("u_mvp", identity);
  shader.SetMat4("u_missing", identity);
  Shader moved(std::move(shader));
  moved.Use();
  Shader assigned(kVertex, kFragment);
  assigned = std::move(moved);
  assigned.Use();
}

// Our own shader source failing to compile is a bug, not a runtime error.
TEST(Shader, DiesOnSourceThatFailsToCompile) {
  if (WhyUnavailable()) {
    GTEST_SKIP() << "no GPU";
  }
  EXPECT_DEATH(Shader("not glsl", kFragment), "failed to compile");
}
