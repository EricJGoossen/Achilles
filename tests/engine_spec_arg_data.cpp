// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks engine::spec::ArgIndex: every traversal's index names the slot of
// the traversal's index tuple it reads, so the aliases must agree with the
// slots the traversals fill. Compile-time only.
#include <cstdint>

#include "engine/spec/arg_data.hpp"

using achilles::engine::spec::ArgIndex;

static_assert(static_cast<std::uint8_t>(ArgIndex::kTarget) == 0);
static_assert(ArgIndex::kParent == ArgIndex::kSource);
static_assert(ArgIndex::kLink == ArgIndex::kSource);
static_assert(ArgIndex::kPartner == ArgIndex::kScene);
static_assert(static_cast<std::uint8_t>(ArgIndex::kScene) == 2);
static_assert(static_cast<std::uint8_t>(ArgIndex::kStructure) == 3);
