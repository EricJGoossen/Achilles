// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A per-axis gain error.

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

// A per-axis gain error: reads (1 + error) times the truth.
// Example: auto v = ScaleError<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct ScaleError {
  // Its settings; the default is off.
  // Example: ScaleError<float>::Params{.error = 0.01F}
  struct Params {
    V error{};  // the gain error per axis; 0 is exact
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
  // Returns: (1 + error) times the value.
  // Example: v = ScaleError<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      const V& value
  ) {
    return MapComponents(value, [&](float component, std::size_t axis) {
      return component * (1.0F + Component(params.error, axis));
    });
  }
};

}  // namespace achilles::domain::error
