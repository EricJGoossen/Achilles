// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for engine::assembly::AssemblerLike, shared by the
// tests of the contracts built on it (assembler, field and view).

#pragma once

#include <concepts>
#include <cstddef>

#include "engine/assembly/assembler_contract.hpp"

namespace achilles::test_support {

// Exactly what AssemblerLike requires. Nothing else: its Value exists only at
// its own scalar, so it doesn't batch (BatchAssemblerLike), and it has no
// Read or Write (AssemblerFitsLayoutLike).
struct AssemblerArchetype {
  using ScalarType = float;
  static constexpr std::size_t kNumFields = 1;
  template <std::same_as<float> T>
  using Value = T;
  static float PaddingSeed() { return 0.0F; }
};
static_assert(engine::assembly::AssemblerLike<AssemblerArchetype>);
static_assert(!engine::assembly::BatchAssemblerLike<AssemblerArchetype>);

}  // namespace achilles::test_support
