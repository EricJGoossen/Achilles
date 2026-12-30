// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/indexing/base_indexing.hpp, checked
// against its concept. Compile-time only.
#include <cstddef>

#include "policy/indexing/base_indexing.hpp"

using achilles::policy::indexing::IndexingPolicyLike;

namespace {

// Exactly what IndexingPolicyLike requires: an empty type with Count.
struct IndexingPolicyArchetype {
  static std::size_t Count(std::size_t rows) { return rows; }
};
static_assert(IndexingPolicyLike<IndexingPolicyArchetype>);
static_assert(!IndexingPolicyLike<int>);

}  // namespace
