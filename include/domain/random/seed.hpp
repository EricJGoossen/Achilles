// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A seed from the system's random source.

#pragma once

#include <cstdint>
#include <random>

namespace achilles::domain::random {

// A seed from the system's random source, for a run that wasn't given one.
//
// Returns: 64 random bits.
// Example: std::uint64_t seed = GenerateSeed();
inline std::uint64_t GenerateSeed() {
  std::random_device device;
  return (static_cast<std::uint64_t>(device()) << 32U) | device();
}

}  // namespace achilles::domain::random
