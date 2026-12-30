// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Drag proportional to the rate.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "domain/error/effect_contract.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"

namespace achilles::domain::error {

// Drag proportional to the rate.
// Example: auto v = ViscousFriction::Apply(params, state, rng, dt, rate, v0);
struct ViscousFriction {
  // Its settings; the default is off.
  // Example: ViscousFriction::Params{.coefficient = 0.01F}
  struct Params {
    float coefficient = 0.0F;  // effort per unit rate
  };
  // It keeps nothing between samples.
  struct State {};

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // rate: the actuator's rate along its axis: rad/s for a torque, m/s for a
  // force. value: the value coming in. Returns: value minus coefficient times
  // rate. Example: v = ViscousFriction::Apply(params, state, rng, dt, rate, v);
  static float Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      float rate,
      float value
  ) {
    return value - (params.coefficient * rate);
  }
};

static_assert(RateEffectLike<ViscousFriction>);

}  // namespace achilles::domain::error
