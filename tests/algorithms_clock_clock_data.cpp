// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/clock/clock_data.hpp: the sim's one clock is one value
// for the whole sim, shared so the attachments read it. Compile-time only.
#include <type_traits>

#include "algorithms/clock/clock_data.hpp"
#include "algorithms/shared_slots.hpp"
#include "engine/binding.hpp"
#include "policy/indexing/global_indexing.hpp"

using achilles::algorithms::SimClockSlot;
using achilles::algorithms::clock::ClockField;
using achilles::algorithms::clock::ClockFieldTraits;

static_assert(std::is_same_v<
              achilles::engine::FieldIndexingT<
                  ClockField,
                  ClockFieldTraits,
                  ClockField::kClock>,
              achilles::policy::indexing::GlobalIndexing>);
static_assert(std::is_same_v<
              ClockFieldTraits<ClockField::kClock>::SharedAs,
              SimClockSlot>);
