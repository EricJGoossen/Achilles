// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for policy/scan/base_scan.hpp, checked against its
// concept. Compile-time only.
#include "policy/scan/base_scan.hpp"

using achilles::policy::scan::ScanLike;

namespace {

// Exactly what ScanLike requires: an empty type saying whether it batches
// and whether it has work.
struct ScanArchetype {
  static constexpr bool kBatchable = false;
  static bool HasWork() { return false; }
};
static_assert(ScanLike<ScanArchetype>);
static_assert(!ScanLike<int>);

}  // namespace
