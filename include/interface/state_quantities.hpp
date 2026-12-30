// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Which quantities state handles reach, and which they can write.

#pragma once

#include <type_traits>

#include "domain/attachment/sim_quantities.hpp"
#include "util/tmp.hpp"

// Which sim quantities a state handle (interface/state_handle.hpp) reaches,
// and which of them it can write: the whole of what a caller can do with
// one, listed by what each quantity is (domain/attachment/sim_quantities.hpp),
// never by what in the sim keeps it.
//
// Every quantity listed here can be read; only those marked ReadWrite can be
// written. To reach another value, give it a quantity and list it here.
namespace achilles::interface {

namespace quantity = domain::attachment::quantity;

// A quantity a state handle can read and write: state the sim keeps from tick
// to tick, so a written value stays until the sim moves it on.
// Example: ReadWrite<quantity::JointPosition>
template <typename Quantity>
struct ReadWrite {
  using Type = Quantity;                   // the quantity
  static constexpr bool kWritable = true;  // a handle may write it
};

// A quantity a state handle can only read: one the sim works out again every
// tick from its state, so a write would be overwritten, or one it caches as it
// starts.
// Example: ReadOnly<quantity::WorldTransform>
template <typename Quantity>
struct ReadOnly {
  using Type = Quantity;                    // the quantity
  static constexpr bool kWritable = false;  // a handle may not write it
};

// Every quantity a state handle reaches, and whether it writes it.
using StateQuantities = util::TypeList<
    ReadWrite<quantity::JointPosition>,
    ReadWrite<quantity::JointVelocity>,
    ReadOnly<quantity::JointAcceleration>,
    ReadOnly<quantity::JointSubspace>,
    ReadOnly<quantity::WorldTransform>,
    ReadOnly<quantity::SpatialVelocity>,
    ReadOnly<quantity::SpatialAcceleration>,
    ReadOnly<quantity::CollisionPose>,
    ReadOnly<quantity::CollisionExtents>,
    ReadOnly<quantity::CollisionRadius>,
    ReadWrite<quantity::VisualPose>,
    ReadWrite<quantity::VisualExtents>,
    ReadWrite<quantity::VisualColor>,
    ReadWrite<quantity::VisualShape>>;

namespace detail {

// Whether Q is listed in List, and as writable: not, for the empty list.
// Example: detail::Listing<Q, StateQuantities>::kWritable
template <typename Q, typename List>
struct Listing {
  static constexpr bool kReadable = false;
  static constexpr bool kWritable = false;
};
// The same, checking Entry, then the rest.
// Example: detail::Listing<Q, StateQuantities>::kReadable
template <typename Q, typename Entry, typename... Rest>
struct Listing<Q, util::TypeList<Entry, Rest...>> {
  using Next = Listing<Q, util::TypeList<Rest...>>;
  static constexpr bool kHere = std::is_same_v<typename Entry::Type, Q>;
  static constexpr bool kReadable = kHere || Next::kReadable;
  static constexpr bool kWritable = kHere ? Entry::kWritable : Next::kWritable;
};

}  // namespace detail

// Whether a state handle can read Q: whether it's listed at all.
template <typename Q>
inline constexpr bool kReadableV =
    detail::Listing<Q, StateQuantities>::kReadable;
// Whether a state handle can write Q: whether it's listed ReadWrite.
template <typename Q>
inline constexpr bool kWritableV =
    detail::Listing<Q, StateQuantities>::kWritable;

}  // namespace achilles::interface
