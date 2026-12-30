// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The speed-effort curve.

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

// The speed-effort curve: all of `stall` at rest, falling linearly to none at
// `free_rate`, and more than `stall` against the motion. For a motor this is
// the bus voltage pushing against back-EMF. 0 stall is no curve.
// Example: auto v = SpeedCurve::Apply(params, state, rng, dt, rate, value);
struct SpeedCurve {
  // Its settings; the default is off.
  // Example: SpeedCurve::Params{.stall = 2.0F, .free_rate = 8.0F}
  struct Params {
    float stall = 0.0F;      // the effort at rest; 0 is no curve
    float free_rate = 0.0F;  // the rate where it falls to none: rad/s or m/s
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
  // force. value: the value coming in. Returns: value clamped to what the curve
  // allows at `rate`. Example: v = SpeedCurve::Apply(params, state, rng, dt,
  // rate, v);
  static float Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      float rate,
      float value
  ) {
    if (params.stall <= 0.0F) {
      return value;
    }
    const float fraction = rate / params.free_rate;
    return std::clamp(
        value,
        -params.stall * (1.0F + fraction),
        params.stall * (1.0F - fraction)
    );
  }
};

static_assert(RateEffectLike<SpeedCurve>);

}  // namespace achilles::domain::error
