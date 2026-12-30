// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks interface/state_quantities.hpp: what a state handle can read, and
// what it can write -- state the sim keeps, never what it works out each
// tick. Compile-time only.
#include "domain/attachment/sim_quantities.hpp"
#include "interface/state_quantities.hpp"

namespace quantity = achilles::domain::attachment::quantity;
using achilles::interface::kReadableV;
using achilles::interface::kWritableV;

namespace {

struct Unlisted {};  // a quantity no state handle reaches

}  // namespace

// Joint state and how a body looks are kept: readable and writable.
static_assert(kReadableV<quantity::JointPosition>);
static_assert(kWritableV<quantity::JointPosition>);
static_assert(kWritableV<quantity::VisualColor>);

// Derived each tick: readable only.
static_assert(kReadableV<quantity::WorldTransform>);
static_assert(!kWritableV<quantity::WorldTransform>);
static_assert(!kWritableV<quantity::JointAcceleration>);

// Unlisted: neither.
static_assert(!kReadableV<Unlisted>);
static_assert(!kWritableV<Unlisted>);
