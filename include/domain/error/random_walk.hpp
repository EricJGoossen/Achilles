// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A bias that wanders.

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

// A bias that wanders: integrated white noise (a gyro's rate random walk,
// an accelerometer's bias instability as a random walk). `density` is the
// walk's strength in reading-units per sqrt(second); each sample the bias
// takes a step of density * sqrt(dt) standard deviations.
// Example: auto v = RandomWalk<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V>
struct RandomWalk {
  // Its settings; the default is off.
  // Example: RandomWalk<float>::Params{.density = 0.001F}
  struct Params {
    float density = 0.0F;  // the noise density, reading units per sqrt(s)
    V initial{};           // the bias it starts from
  };
  // What it keeps between samples: the bias it has wandered to.
  struct State {
    V bias{};              // the bias it has wandered to
    bool started = false;  // whether it has taken its initial bias
  };

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // value: the value coming in.
  // Returns: value plus the wandering bias.
  // Example: v = RandomWalk<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params, State& state, Rng& rng, float dt, const V& value
  ) {
    if (!state.started) {
      state.bias = params.initial;
      state.started = true;
    }
    const float step = params.density * std::sqrt(std::max(dt, 0.0F));
    state.bias = MapComponents(state.bias, [&](float bias, std::size_t) {
      return bias + (step * rng.Normal());
    });
    return value + state.bias;
  }
};

}  // namespace achilles::domain::error
