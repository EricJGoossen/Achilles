// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/filter/base_filter.hpp, checked against
// its concept. Compile-time only.
#include <cstddef>

#include "domain/archetype/archetype.hpp"
#include "policy/filter/base_filter.hpp"

using achilles::domain::archetype::Archetype;
using achilles::policy::filter::PairFilterLike;

namespace {

// Exactly what PairFilterLike requires: an empty type with a per-row Key
// and a pair test on two keys. Admits every pair.
struct PairFilterArchetype {
  static int Key(const Archetype& /*archetype*/, std::size_t /*joint*/) {
    return 0;
  }
  static bool Admits(int /*a*/, int /*b*/) { return true; }
};
static_assert(PairFilterLike<PairFilterArchetype>);
static_assert(!PairFilterLike<int>);

}  // namespace
