// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What a topology a traversal walks must provide.

#pragma once

#include <concepts>
#include <cstddef>

namespace achilles::domain::topology {

// Guarantees T is a topology a traversal can walk: a row count, and each
// row's source by index.
template <typename T>
concept TopologyLike = requires(const T& topology) {
  { topology.Size() } -> std::convertible_to<std::size_t>;
  { topology[0] } -> std::convertible_to<std::size_t>;
};

}  // namespace achilles::domain::topology
