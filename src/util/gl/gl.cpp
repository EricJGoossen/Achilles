// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for util/gl/gl.hpp.

#include "util/gl/gl.hpp"

#include <EGL/egl.h>

#include <bit>
#include <optional>
#include <string>

namespace achilles::util::gl {

namespace {

// One GL entry point from the driver.
//
// Fn: its function pointer type.
// name: its GL name.
// missing: (out) the first entry point the driver lacked, if empty before.
// Returns: the function, or nullptr when the driver lacks it.
// Example: auto fn = Load<GenVertexArraysFn>("glGenVertexArrays", &missing);
template <typename Fn>
Fn Load(const char* name, std::string* missing) {
  auto* proc = eglGetProcAddress(name);
  if (proc == nullptr) {
    if (missing->empty()) {
      *missing = name;
    }
    return nullptr;
  }
  // eglGetProcAddress returns an opaque void(*)(); converting it to the
  // entry point's real signature is what every GL loader does. std::bit_cast
  // needs equal sizes, which every function pointer has.
  return std::bit_cast<Fn>(proc);
}

}  // namespace

std::optional<std::string> LoadGLFunctions() {
  if (g_functions.gen_vertex_arrays != nullptr) {
    return std::nullopt;
  }
  std::string missing;
  g_functions.gen_vertex_arrays =
      Load<GenVertexArraysFn>("glGenVertexArrays", &missing);
  g_functions.bind_vertex_array =
      Load<BindVertexArrayFn>("glBindVertexArray", &missing);
  g_functions.delete_vertex_arrays =
      Load<DeleteVertexArraysFn>("glDeleteVertexArrays", &missing);
  g_functions.gen_buffers = Load<GenBuffersFn>("glGenBuffers", &missing);
  g_functions.bind_buffer = Load<BindBufferFn>("glBindBuffer", &missing);
  g_functions.buffer_data = Load<BufferDataFn>("glBufferData", &missing);
  g_functions.delete_buffers =
      Load<DeleteBuffersFn>("glDeleteBuffers", &missing);
  g_functions.vertex_attrib_pointer =
      Load<VertexAttribPointerFn>("glVertexAttribPointer", &missing);
  g_functions.enable_vertex_attrib_array =
      Load<EnableVertexAttribArrayFn>("glEnableVertexAttribArray", &missing);
  g_functions.create_shader = Load<CreateShaderFn>("glCreateShader", &missing);
  g_functions.shader_source = Load<ShaderSourceFn>("glShaderSource", &missing);
  g_functions.compile_shader =
      Load<CompileShaderFn>("glCompileShader", &missing);
  g_functions.get_shaderiv = Load<GetShaderivFn>("glGetShaderiv", &missing);
  g_functions.get_shader_info_log =
      Load<GetShaderInfoLogFn>("glGetShaderInfoLog", &missing);
  g_functions.delete_shader = Load<DeleteShaderFn>("glDeleteShader", &missing);
  g_functions.create_program =
      Load<CreateProgramFn>("glCreateProgram", &missing);
  g_functions.attach_shader = Load<AttachShaderFn>("glAttachShader", &missing);
  g_functions.link_program = Load<LinkProgramFn>("glLinkProgram", &missing);
  g_functions.get_programiv = Load<GetProgramivFn>("glGetProgramiv", &missing);
  g_functions.get_program_info_log =
      Load<GetProgramInfoLogFn>("glGetProgramInfoLog", &missing);
  g_functions.use_program = Load<UseProgramFn>("glUseProgram", &missing);
  g_functions.delete_program =
      Load<DeleteProgramFn>("glDeleteProgram", &missing);
  g_functions.get_uniform_location =
      Load<GetUniformLocationFn>("glGetUniformLocation", &missing);
  g_functions.uniform_matrix4fv =
      Load<UniformMatrix4fvFn>("glUniformMatrix4fv", &missing);
  g_functions.uniform3f = Load<Uniform3fFn>("glUniform3f", &missing);
  g_functions.uniform1f = Load<Uniform1fFn>("glUniform1f", &missing);
  g_functions.uniform4f = Load<Uniform4fFn>("glUniform4f", &missing);
  g_functions.uniform1i = Load<Uniform1iFn>("glUniform1i", &missing);
  g_functions.buffer_sub_data =
      Load<BufferSubDataFn>("glBufferSubData", &missing);
  g_functions.vertex_attrib_divisor =
      Load<VertexAttribDivisorFn>("glVertexAttribDivisor", &missing);
  g_functions.draw_elements_instanced =
      Load<DrawElementsInstancedFn>("glDrawElementsInstanced", &missing);
  g_functions.gen_framebuffers =
      Load<GenFramebuffersFn>("glGenFramebuffers", &missing);
  g_functions.bind_framebuffer =
      Load<BindFramebufferFn>("glBindFramebuffer", &missing);
  g_functions.delete_framebuffers =
      Load<DeleteFramebuffersFn>("glDeleteFramebuffers", &missing);
  g_functions.framebuffer_texture_2d =
      Load<FramebufferTexture2DFn>("glFramebufferTexture2D", &missing);
  g_functions.framebuffer_renderbuffer =
      Load<FramebufferRenderbufferFn>("glFramebufferRenderbuffer", &missing);
  g_functions.check_framebuffer_status =
      Load<CheckFramebufferStatusFn>("glCheckFramebufferStatus", &missing);
  g_functions.gen_renderbuffers =
      Load<GenRenderbuffersFn>("glGenRenderbuffers", &missing);
  g_functions.bind_renderbuffer =
      Load<BindRenderbufferFn>("glBindRenderbuffer", &missing);
  g_functions.renderbuffer_storage =
      Load<RenderbufferStorageFn>("glRenderbufferStorage", &missing);
  g_functions.delete_renderbuffers =
      Load<DeleteRenderbuffersFn>("glDeleteRenderbuffers", &missing);
  g_functions.draw_buffers = Load<DrawBuffersFn>("glDrawBuffers", &missing);
  g_functions.clear_bufferfv =
      Load<ClearBufferfvFn>("glClearBufferfv", &missing);
  g_functions.map_buffer_range =
      Load<MapBufferRangeFn>("glMapBufferRange", &missing);
  g_functions.unmap_buffer = Load<UnmapBufferFn>("glUnmapBuffer", &missing);
  g_functions.active_texture =
      Load<ActiveTextureFn>("glActiveTexture", &missing);
  if (!missing.empty()) {
    g_functions = {};
    return "OpenGL lacks " + missing + ": the driver has no OpenGL 3.3 core.";
  }
  return std::nullopt;
}

}  // namespace achilles::util::gl
