// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Console output helpers.

#pragma once

#include <iostream>

namespace achilles::util {

// Prints `message` to stderr as a warning. Inline because interface's headers
// include it, so a program of several translation units links once.
//
// message: what went wrong.
// Returns: false, so a caller can return the result.
// Example: util::Warning("sim config: using the defaults");
inline bool Warning(const char* message) {
  std::cerr << "[WARNING] " << message << "\n";
  return false;
}

// Prints `message`, then `error`, to stderr as a warning.
//
// message: what went wrong.
// error: the underlying error, such as an exception's what().
// Returns: false, so a caller can return the result.
// Example: util::Warning("couldn't read config", e.what());
inline bool Warning(const char* message, const char* error) {
  std::cerr << "[WARNING] " << message << ": " << error << "\n";
  return false;
}
}  // namespace achilles::util