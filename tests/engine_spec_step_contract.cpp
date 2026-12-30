// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for engine/spec/step_contract.hpp, checked against
// its concept. Compile-time only.
#include <cstdint>

#include "engine/spec/step_contract.hpp"

using achilles::engine::spec::StepLike;

namespace {

enum class StepField : std::uint8_t { kValue, kCount };

// Exactly what StepLike requires: the field enum it steps.
struct StepArchetype {
  using FieldEnum = StepField;
};
static_assert(StepLike<StepArchetype>);
static_assert(!StepLike<int>);

// A FieldEnum that isn't a field enum (no kCount) isn't a step's.
struct NotAStep {
  using FieldEnum = int;
};
static_assert(!StepLike<NotAStep>);

}  // namespace
