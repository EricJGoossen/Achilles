// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetypes for domain/error/effect_contract.hpp, each checked
// against its concept. Compile-time only: every check is a static_assert.
#include "domain/error/effect_contract.hpp"

using achilles::domain::error::EffectLike;
using achilles::domain::error::ErrorValueLike;
using achilles::domain::error::RateEffectLike;
using achilles::domain::error::Rng;
using achilles::domain::error::Vec3;

namespace {

// ErrorValueLike is a closed set of value types, so its archetype is the
// smallest of them.
using ErrorValueArchetype = float;
static_assert(ErrorValueLike<ErrorValueArchetype>);
static_assert(ErrorValueLike<Vec3>);
static_assert(!ErrorValueLike<double>);

// Exactly what EffectLike requires, on a float. Nothing else.
struct EffectArchetype {
  struct Params {};
  struct State {};
  static float Apply(
      const Params& /*params*/,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      const float& value
  ) {
    return value;
  }
};
static_assert(EffectLike<EffectArchetype, float>);
static_assert(!EffectLike<EffectArchetype, Vec3>);

// Exactly what RateEffectLike requires. Nothing else.
struct RateEffectArchetype {
  struct Params {};
  struct State {};
  static float Apply(
      const Params& /*params*/,
      State& /*state*/,
      Rng& /*rng*/,
      float /*dt*/,
      float /*rate*/,
      float value
  ) {
    return value;
  }
};
static_assert(RateEffectLike<RateEffectArchetype>);
static_assert(!RateEffectLike<EffectArchetype>);

}  // namespace
