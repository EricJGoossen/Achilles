// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// White noise given per sample.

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

// White noise given per sample: `sigma` is the standard deviation of each
// sample, whatever the rate -- a lidar's range noise, say, which a datasheet
// gives this way rather than as a density.
// Example: auto v = SampleNoise<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct SampleNoise {
  // Its settings; the default is off.
  // Example: SampleNoise<float>::Params{.sigma = 0.02F}
  struct Params {
    float sigma = 0.0F;  // the standard deviation per sample, in reading units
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
  // Returns: value plus noise of sigma.
  // Example: v = SampleNoise<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& /*state*/,
      Rng& rng,
      float /*dt*/,
      const V& value
  ) {
    if (params.sigma == 0.0F) {
      return value;
    }
    return MapComponents(value, [&](float component, std::size_t) {
      return component + (params.sigma * rng.Normal());
    });
  }
};

}  // namespace achilles::domain::error
