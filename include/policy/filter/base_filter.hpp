// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every pair filter derives from, and its concept.

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/topology/joint_topology.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::filter {

// Guarantees F decides which rows ever pair up, from their archetypes' own
// data:
// Key(archetype, joint) reads whatever one row's answer depends on, once
// per row, and Admits(a, b) is the pair test on two rows' keys.
template <typename F>
concept PairFilterLike =
    std::is_empty_v<F> &&
    requires(const domain::archetype::Archetype& archetype) {
      {
        F::Admits(F::Key(archetype, 0), F::Key(archetype, 0))
      } -> std::same_as<bool>;
    };

}  // namespace achilles::policy::filter
