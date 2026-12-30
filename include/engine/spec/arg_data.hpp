// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Which field and which index an op argument reads or writes.

#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>

#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::spec {

// Which of the indices a traversal hands an Op an argument is read from or
// written to: a position, not a flag. OpInvoker packs every index into one
// tuple in this order, and an argument picks its own by std::get, never by a
// branch. Not every traversal fills every slot (policy/traversal/).
enum class ArgIndex : uint8_t {
  kTarget = 0,        // the row or lane group being visited
  kSource = 1,        // the traversal's second index, whatever it makes it
  kParent = kSource,  // a TreeTraversal's: the parent group
  kLink = kSource,    // a LinkedTraversal's: the row a list entry is on
  kScene = 2,         // a scanning RowTraversal's: a row of the second layout
  kPartner = kScene,  // a PairTraversal's: the partners' lane group
  kStructure = 3,     // a PairTraversal's PairStructure, a fact, not an index
};

// One argument to gather (or scatter) for an Op: `field` selects which
// field to read from (or write to) the View, and `index` selects which of
// the traversal's indices to do so at. A field whose own Indexing policy
// isn't per-row (e.g. policy::indexing::GlobalIndexing) may resolve from every
// index regardless; see policy/indexing/base_indexing.hpp.
// Example: ArgData{ABAField::kJointVelocity, ArgIndex::kTarget}
template <FieldEnumLike EnumT>
struct ArgData {
  EnumT field;     // which field
  ArgIndex index;  // at which of the traversal's indices
};

}  // namespace achilles::engine::spec
