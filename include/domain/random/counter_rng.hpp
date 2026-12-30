// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A counter-based generator; each draw depends only on stream, counter and
// index.

#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>

namespace achilles::domain::random {

// A counter-based random generator: every draw is a pure function of
// (stream, counter, draw index), with no state carried between ticks, so an
// instance's noise is the same whichever thread runs it, in whatever order.
// Mixes with SplitMix64's finalizer: not cryptographic, but well distributed.
// Example: CounterRng rng(stream, tick); float n = rng.Normal();
class CounterRng {
 public:
  // A generator for one instance at one moment.
  //
  // stream: which instance (StreamKey).
  // counter: which moment, such as its tick.
  // Example: CounterRng rng(stream, tick);
  CounterRng(std::uint64_t stream, std::uint64_t counter)
      : key_(Mix(stream ^ Mix(counter + kGolden))) {}

  // The next 64 random bits.
  //
  // Returns: the bits.
  // Example: std::uint64_t b = rng.Bits();
  std::uint64_t Bits() {
    ++draw_;
    return Mix(key_ + (kGolden * draw_));
  }

  // The next uniform draw, from a draw's top 24 bits.
  //
  // Returns: a value in [0, 1).
  // Example: float u = rng.Uniform();
  float Uniform() {
    return static_cast<float>(Bits() >> kFloatShift) * kFloatUnit;
  }

  // The next standard normal draw (mean 0, variance 1), by Box-Muller: one of
  // the pair, so each costs two uniforms.
  //
  // Returns: the draw.
  // Example: float noise = sigma * rng.Normal();
  float Normal() {
    // (0, 1], so the log is finite.
    float u1 = static_cast<float>((Bits() >> kFloatShift) + 1) * kFloatUnit;
    float u2 = Uniform();
    return std::sqrt(-2.0F * std::log(u1)) *
           std::cos(2.0F * std::numbers::pi_v<float> * u2);
  }

 private:
  // 2^64 over the golden ratio: spreads consecutive counters apart.
  static constexpr std::uint64_t kGolden = 0x9E3779B97F4A7C15ULL;
  // A float's 24 mantissa bits: the top 24 bits of a draw, scaled by 2^-24.
  static constexpr int kFloatShift = 40;                   // 64 - 24 bits
  static constexpr float kFloatUnit = 1.0F / 16777216.0F;  // 2^-24

  // SplitMix64's finalizer: scrambles every bit of `x` into every bit out.
  //
  // x: the value.
  // Returns: the mixed value.
  // Example: std::uint64_t key = Mix(stream ^ Mix(counter));
  static constexpr std::uint64_t Mix(std::uint64_t x) {
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
  }

  std::uint64_t key_;       // the mixed (stream, counter)
  std::uint64_t draw_ = 0;  // draws taken so far

  friend constexpr std::uint64_t StreamKey(std::uint64_t, std::uint64_t);
};

// The stream for one instance of a sim: distinct per instance, and a
// different set for every seed.
//
// seed: the sim's seed.
// index: the instance.
// Returns: the stream.
// Example: CounterRng rng(StreamKey(seed, i), tick);
constexpr std::uint64_t StreamKey(std::uint64_t seed, std::uint64_t index) {
  return CounterRng::Mix(seed ^ CounterRng::Mix(index + CounterRng::kGolden));
}

}  // namespace achilles::domain::random
