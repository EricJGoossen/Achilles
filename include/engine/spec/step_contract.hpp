// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What a step must declare: StepLike.

#pragma once

#include <concepts>
#include <cstddef>

#include "engine/spec/field_contract.hpp"

namespace achilles::engine::spec {

// Guarantees T is a Step: one stage of a tick, stepped from a list
// (SimContext::Step<List>). FieldEnum names the hosted Algorithm whose View
// it runs over; a static Step(sim_state, sim_config, dt) does the work. By
// convention a Step is one engine::op_invoker::Step call (EveryRowStep). It
// is a template on SimStateT, so only FieldEnum is checked here; which
// stages run, in what order, belongs to the step list.
template <typename T>
concept StepLike =
    requires { typename T::FieldEnum; } && FieldEnumLike<typename T::FieldEnum>;

}  // namespace achilles::engine::spec
