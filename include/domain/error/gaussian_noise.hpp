// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// White noise.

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

// White noise. `density` is the noise density in reading-units per
// sqrt(Hz) -- the datasheet figure -- so a sample's standard deviation is
// density / sqrt(dt): sampling faster sees more noise per sample, the same
// noise power overall.
// Example: auto v = GaussianNoise<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct GaussianNoise {
  // Its settings; the default is off.
  // Example: GaussianNoise<float>::Params{.density = 0.01F}
  struct Params {
    float density = 0.0F;  // the noise density, reading units per sqrt(Hz)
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
  // Returns: value plus noise of sigma density / sqrt(dt).
  // Example: v = GaussianNoise<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params, State& /*state*/, Rng& rng, float dt, const V& value
  ) {
    if (params.density == 0.0F || dt <= 0.0F) {
      return value;
    }
    const float sigma = params.density / std::sqrt(dt);
    return MapComponents(value, [&](float component, std::size_t) {
      return component + (sigma * rng.Normal());
    });
  }
};

}  // namespace achilles::domain::error
