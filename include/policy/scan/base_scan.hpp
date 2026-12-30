// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every scan derives from, and ScanLike.

#pragma once

#include <concepts>
#include <cstdint>
#include <type_traits>

namespace achilles::policy::scan {

// Guarantees S answers what a traversal asks a scan: whether it can run
// batched, Visit for each
// row group, and HasWork for whether an op's Initialize should run at all.
template <typename S>
concept ScanLike = std::is_empty_v<S> && requires {
  { S::kBatchable } -> std::convertible_to<bool>;
  { S::HasWork() } -> std::convertible_to<bool>;
};

// What every scan derives from: always work to do, unless the scan says
// otherwise. Never used polymorphically.
// Example: struct NoScan : BaseScan { ... };
struct BaseScan {
  // Whether an op's Initialize should run: always, by default.
  //
  // Rest: whatever the Step was given after the rows.
  // Returns: true.
  // Example: if (Scan::HasWork(rest...)) { ... }
  template <typename... Rest>
  static constexpr bool HasWork(const Rest&... /*rest*/) {
    return true;
  }
};

// What a pass over pairs knows about one lane group of them, handed to an Op
// through its tuple's ArgIndex::kStructure slot (see kTraversalInputs,
// engine/spec/op_contract.hpp): bit t of distinct_lanes is set when lane t
// is a pair at all, not padding (see policy::ordering::PairOrdering for which
// pairs are: a real row above the source, neither row the other's parent,
// admitted by the ordering's filter). Whether the pair matters this tick is the
// Op's own business.
// Example: if (structure.distinct_lanes & (1U << lane)) { ... }
struct PairStructure {
  std::uint64_t distinct_lanes;  // bit t: lane t is a real pair
};

}  // namespace achilles::policy::scan
