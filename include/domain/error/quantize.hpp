// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Finite resolution.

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

// Finite resolution: each component rounded to the nearest multiple of
// `resolution` (an ADC's LSB, an encoder's count). 0 is continuous.
// Example: auto v = Quantize<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct Quantize {
  // Its settings; the default is off.
  // Example: Quantize<float>::Params{.resolution = 0.001F}
  struct Params {
    float resolution = 0.0F;  // the step, in reading units; 0 is continuous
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
  // Returns: value rounded to the nearest multiple of resolution.
  // Example: v = Quantize<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      const V& value
  ) {
    if (params.resolution <= 0.0F) {
      return value;
    }
    return MapComponents(value, [&](float component, std::size_t) {
      return std::round(component / params.resolution) * params.resolution;
    });
  }
};

}  // namespace achilles::domain::error
