// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A fixed offset (a gyro's turn-on bias, an encoder's zero offset).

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

// A fixed offset (a gyro's turn-on bias, an encoder's zero offset).
// Example: auto v = ConstantBias<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct ConstantBias {
  // Its settings; the default is off.
  // Example: ConstantBias<float>::Params{.bias = 0.01F}
  struct Params {
    V bias{};  // the offset, in reading units
  };
  // It keeps nothing between samples.
  struct State {};

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // value: the value coming in.
  // Returns: value plus the bias.
  // Example: v = ConstantBias<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      const V& value
  ) {
    return value + params.bias;
  }
};

}  // namespace achilles::domain::error
