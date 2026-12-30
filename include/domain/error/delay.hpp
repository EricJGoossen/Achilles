// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Latency.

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

// Latency: reports the value from `samples` samples ago (until that many
// have been taken, the oldest one it has). At most MaxSamples - 1 -- the
// capacity is fixed so the state's size is, but the delay itself is
// runtime configuration.
// Example: auto v = Delay<float>::Apply(params, state, rng, dt, value);
template <ErrorValueLike V, std::size_t MaxSamples = 16>
struct Delay {
  static_assert(MaxSamples >= 1);

  // Its settings; the default is off.
  // Example: Delay<float>::Params{.samples = 3}
  struct Params {
    std::uint32_t samples = 0;  // how many samples late, below MaxSamples
  };
  // What it keeps between samples: the last MaxSamples values, as a ring.
  struct State {
    std::array<V, MaxSamples> ring{};  // the last MaxSamples values
    std::uint32_t head = 0;            // where the next value goes
    std::uint32_t filled = 0;          // how many values it holds
  };

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // value: the value coming in.
  // Returns: the value from `samples` samples ago.
  // Example: v = Delay<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params,
      State& state,
      Rng& /*rng*/,
      float /*dt*/,
      const V& value
  ) {
    state.ring[state.head] = value;
    state.filled =
        std::min<std::uint32_t>(state.filled + 1, std::uint32_t{MaxSamples});
    const std::uint32_t delay = std::min(params.samples, state.filled - 1);
    const std::uint32_t read =
        (state.head + std::uint32_t{MaxSamples} - delay) %
        std::uint32_t{MaxSamples};
    state.head = (state.head + 1) % std::uint32_t{MaxSamples};
    return state.ring[read];
  }
};

}  // namespace achilles::domain::error
