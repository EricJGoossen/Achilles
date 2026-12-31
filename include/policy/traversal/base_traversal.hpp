// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every traversal derives from, its concept, and the direction
// it walks in.
// Doc: docs/code/policy_traversal_base_traversal.md

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>

#include "domain/topology/joint_topology.hpp"
#include "domain/topology/pair_topology.hpp"

namespace achilles::policy::traversal {

// Which way a traversal walks its rows.
enum class Direction : uint8_t {
  kForward,   // first row to last: parents before children
  kBackward,  // last row to first: children before parents
};

// What every traversal derives from: its direction, and its stride -- how
// many raw rows one step covers: 1 for a scalar Op, a batched Op's lane count
// otherwise. A topology counts raw rows but a batched View indexes lane
// groups, so a strided traversal walks Size() / Stride groups and divides
// each parent by Stride; the ordering pads so a group never straddles two
// tree positions. Never used polymorphically.
// Example: struct RowTraversal : BaseTraversal<Dir, Stride> { ... };
template <Direction Dir, size_t Stride>
struct BaseTraversal {
  static constexpr Direction kDirection = Dir;  // which way it walks
  static constexpr size_t kStride = Stride;     // raw rows per step
};

namespace detail {

// Stands in for both shapes a traversal's rows can take -- a topology (Size()
// and operator[]) or a bare count -- so TraversalLike can probe any traversal
// without knowing which it is.
// Example: requires(detail::TraversalProbe rows) { T::Apply(callable, rows); }
struct TraversalProbe {
  size_t Size() const { return 0; }                // a topology's
  size_t operator[](size_t) const { return 0; }    // a topology's
  size_t SegmentBegin(size_t) const { return 0; }  // a segmented one's
  size_t SegmentEnd(size_t) const { return 0; }    // a segmented one's
  explicit operator size_t() const { return 0; }   // a bare count's
};

// The least a gated pass's gate can be (scan::PairGateLike).
// Example: requires(detail::PairGateProbe g) { T::Apply(f, rows, pairs, g); }
struct PairGateProbe {
  bool Open(size_t /*group*/) const { return true; }  // opens every group
};

}  // namespace detail

// Guarantees T is a traversal: default-constructible, with a kDirection, a
// static Apply driving a callable over every (target, source) index pair, and
// an InitOp calling an Op's Initialize once at the base row. A pass over pairs
// takes the pair topology after the rows, and a gated one its gate after that.
// A traversal is handed everything
// the Step was, so passes wanting different things share one Step.
template <typename T>
concept TraversalLike =
    std::is_default_constructible_v<T> &&
    requires {
      { T::kDirection } -> std::same_as<const Direction&>;
    } &&
    ((
         requires(
             void (&callable)(size_t, size_t), detail::TraversalProbe topology
         ) {
           { T::Apply(callable, topology) } -> std::same_as<void>;
         } &&
         requires(void (&callable)(size_t), detail::TraversalProbe topology) {
           { T::InitOp(callable, topology) } -> std::same_as<void>;
         }
     ) ||
     // A pass over pairs (PairTraversal) takes the pair topology after the
     // rows.
     (
         requires(
             void (&callable)(size_t, size_t),
             detail::TraversalProbe topology,
             const domain::topology::PairTopology& pairs
         ) {
           { T::Apply(callable, topology, pairs) } -> std::same_as<void>;
         } &&
         requires(
             void (&callable)(size_t),
             detail::TraversalProbe topology,
             const domain::topology::PairTopology& pairs
         ) {
           { T::InitOp(callable, topology, pairs) } -> std::same_as<void>;
         }
     ) ||
     // A gated pass over pairs (GatedPairTraversal) takes a gate after the
     // pair topology.
     (
         requires(
             void (&callable)(size_t, size_t),
             detail::TraversalProbe topology,
             const domain::topology::PairTopology& pairs,
             detail::PairGateProbe gate
         ) {
           { T::Apply(callable, topology, pairs, gate) } -> std::same_as<void>;
         } &&
         requires(
             void (&callable)(size_t),
             detail::TraversalProbe topology,
             const domain::topology::PairTopology& pairs,
             detail::PairGateProbe gate
         ) {
           { T::InitOp(callable, topology, pairs, gate) } -> std::same_as<void>;
         }
     ));

}  // namespace achilles::policy::traversal
