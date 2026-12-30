// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The standard error model.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>

#include "domain/error/constant_bias.hpp"
#include "domain/error/delay.hpp"
#include "domain/error/effect_contract.hpp"
#include "domain/error/gaussian_noise.hpp"
#include "domain/error/quantize.hpp"
#include "domain/error/random_walk.hpp"
#include "domain/error/sample_noise.hpp"
#include "domain/error/saturate.hpp"
#include "domain/error/scale_error.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/setting/setting.hpp"

namespace achilles::domain::error {

// The standard error model: the value goes through, in order, gain error,
// fixed bias, wandering bias, white noise of either kind, the range, finite
// resolution, and latency -- the terms a datasheet (and an Allan-variance plot)
// specifies. Every stage defaults to off, so a default ErrorModel is an ideal
// part; configure only the terms a part actually has.
// Example: auto reading = ErrorModel<float>::Apply(params, state, rng, dt, x);
template <ErrorValueLike V, std::size_t MaxDelaySamples = 16>
struct ErrorModel {
  using Scale = ScaleError<V>;
  using Bias = ConstantBias<V>;
  using Walk = RandomWalk<V>;
  using Noise = GaussianNoise<V>;
  using PerSampleNoise = SampleNoise<V>;
  using Range = Saturate<V>;
  using Resolution = Quantize<V>;
  using Latency = Delay<V, MaxDelaySamples>;

  // Its settings: every stage defaults to off.
  // Example: ErrorModel<float>::Params{.bias = {.bias = 0.01F}}
  struct Params {
    typename Scale::Params scale{};                  // gain error
    typename Bias::Params bias{};                    // fixed offset
    typename Walk::Params walk{};                    // wandering bias
    typename Noise::Params noise{};                  // white noise, by density
    typename PerSampleNoise::Params sample_noise{};  // white noise, per sample
    typename Range::Params range{};                  // measurement range
    typename Resolution::Params resolution{};        // finite resolution
    typename Latency::Params latency{};              // delay, in samples

    // Each stage's .arow setting, read by interface::AttachmentSettings.
    static constexpr auto kSettings = std::tuple{
        setting::Setting{"scale_error", &Params::scale, &Scale::Params::error},
        setting::Setting{"bias", &Params::bias, &Bias::Params::bias},
        setting::Setting{
            "bias_instability", &Params::walk, &Walk::Params::density
        },
        setting::Setting{
            "noise_density", &Params::noise, &Noise::Params::density
        },
        setting::Setting{
            "noise_sigma", &Params::sample_noise, &PerSampleNoise::Params::sigma
        },
        setting::Setting{"range", &Params::range, &Range::Params::limit},
        setting::Setting{
            "resolution", &Params::resolution, &Resolution::Params::resolution
        },
        setting::Setting{
            "delay_samples", &Params::latency, &Latency::Params::samples
        },
    };

    // What's wrong with these params -- a delay the ring can't hold -- or
    // nothing.
    //
    // Returns: what's wrong, or nothing.
    // Example: if (auto why = params.WhyInvalid()) { ... }
    std::optional<std::string> WhyInvalid() const {
      if (latency.samples >= MaxDelaySamples) {
        return "delay_samples must be below " +
               std::to_string(MaxDelaySamples) + ".";
      }
      return std::nullopt;
    }
  };

  // What it keeps between samples: each stage's own state.
  struct State {
    typename Scale::State scale{};                  // gain error
    typename Bias::State bias{};                    // fixed offset
    typename Walk::State walk{};                    // wandering bias
    typename Noise::State noise{};                  // white noise, by density
    typename PerSampleNoise::State sample_noise{};  // white noise, per sample
    typename Range::State range{};                  // measurement range
    typename Resolution::State resolution{};        // finite resolution
    typename Latency::State latency{};              // delay, in samples
  };

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // value: the value coming in.
  // Returns: the value through every stage, in order.
  // Example: v = ErrorModel<float>::Apply(params, state, rng, dt, v);
  static V Apply(
      const Params& params, State& state, Rng& rng, float dt, const V& value
  ) {
    V reading = Scale::Apply(params.scale, state.scale, rng, dt, value);
    reading = Bias::Apply(params.bias, state.bias, rng, dt, reading);
    reading = Walk::Apply(params.walk, state.walk, rng, dt, reading);
    reading = Noise::Apply(params.noise, state.noise, rng, dt, reading);
    reading = PerSampleNoise::Apply(
        params.sample_noise, state.sample_noise, rng, dt, reading
    );
    reading = Range::Apply(params.range, state.range, rng, dt, reading);
    reading = Resolution::Apply(
        params.resolution, state.resolution, rng, dt, reading
    );
    return Latency::Apply(params.latency, state.latency, rng, dt, reading);
  }
};

static_assert(EffectLike<ErrorModel<float>, float>);

static_assert(EffectLike<ErrorModel<Vec3>, Vec3>);

}  // namespace achilles::domain::error
