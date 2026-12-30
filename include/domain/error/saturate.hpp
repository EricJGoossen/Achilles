// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The measurement range.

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

// The measurement range: each component clamped to [-limit, limit]. 0 is
// unlimited.
// Example: auto v = Saturate<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct Saturate {
  // Its settings; the default is off.
  // Example: Saturate<float>::Params{.limit = 10.0F}
  struct Params {
    float limit =
        0.0F;  // the largest magnitude, in reading units; 0 is unlimited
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
  // Returns: value clamped to [-limit, limit].
  // Example: v = Saturate<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      const V& value
  ) {
    if (params.limit <= 0.0F) {
      return value;
    }
    return MapComponents(value, [&](float component, std::size_t) {
      return std::clamp(component, -params.limit, params.limit);
    });
  }
};

}  // namespace achilles::domain::error
