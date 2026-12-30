// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Drag of a constant size against the motion, smoothed through zero rate so the
// step it would take at rest doesn't chatter an explicit integrator.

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

// Drag of a constant size against the motion, smoothed through zero rate so
// the step it would take at rest doesn't chatter an explicit integrator.
// Example: auto v = CoulombFriction::Apply(params, state, rng, dt, rate, v0);
struct CoulombFriction {
  // Its settings; the default is off.
  // Example: CoulombFriction::Params{.level = 0.05F}
  struct Params {
    float level = 0.0F;      // its size, in the effort's unit
    float smoothing = 2.0F;  // the rate over which it ramps up (tanh)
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
  // force. value: the value coming in. Returns: value minus level tanh(rate /
  // smoothing). Example: v = CoulombFriction::Apply(params, state, rng, dt,
  // rate, v);
  static float Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      float rate,
      float value
  ) {
    if (params.level == 0.0F) {
      return value;
    }
    return value - (params.level * std::tanh(rate / params.smoothing));
  }
};

static_assert(RateEffectLike<CoulombFriction>);

}  // namespace achilles::domain::error
