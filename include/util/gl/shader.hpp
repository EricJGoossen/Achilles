// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A compiled and linked GL program.

#pragma once

#include <array>
#include <string_view>

#include "util/gl/gl.hpp"

namespace achilles::util::gl {

// A compiled and linked GL program, owned for its lifetime (move-only). Source
// is passed in as inline GLSL, so there's no asset path to resolve.
// Example: Shader shader(kVertexSource, kFragmentSource); shader.Use();
class Shader {
 public:
  // Compiles and links the program.
  //
  // vertex_source: the vertex shader's GLSL.
  // fragment_source: the fragment shader's GLSL.
  // Requires: a current GL context, and sources that compile and link.
  // Example: Shader shader(kVertexSource, kFragmentSource);
  Shader(std::string_view vertex_source, std::string_view fragment_source);
  ~Shader();

  Shader(const Shader&) = delete;
  Shader& operator=(const Shader&) = delete;
  Shader(Shader&& other) noexcept;
  Shader& operator=(Shader&& other) noexcept;

  // Makes this the current program.
  //
  // Example: shader.Use();
  void Use() const;

  // Sets a 4x4 matrix uniform on the current program. A name not in the program
  // (optimized out, say) is ignored, so a caller needn't know which uniforms
  // survived compilation.
  //
  // name: the uniform's name.
  // column_major: the matrix, in GL's column-major order.
  // Example: shader.SetMat4("u_view", view);
  void SetMat4(const char* name, const std::array<float, 16>& column_major)
      const;

 private:
  GLuint program_ = 0;  // the linked program
};

}  // namespace achilles::util::gl
