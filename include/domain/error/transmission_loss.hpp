// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A transmission's loss.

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

// A transmission's loss: (1 - efficiency) of the effort when it drives the
// load, nothing when the load back-drives it.
// Example: auto v = TransmissionLoss::Apply(params, state, rng, dt, rate, v0);
struct TransmissionLoss {
  // Its settings; the default is off.
  // Example: TransmissionLoss::Params{.efficiency = 0.9F}
  struct Params {
    float efficiency = 1.0F;  // the fraction that drives the load, in (0, 1]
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
  // force. value: the value coming in. Returns: the effort after the loss.
  // Example: v = TransmissionLoss::Apply(params, state, rng, dt, rate, v);
  static float Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      float rate,
      float value
  ) {
    return value * rate >= 0.0F ? value * params.efficiency : value;
  }
};

static_assert(RateEffectLike<TransmissionLoss>);

}  // namespace achilles::domain::error
