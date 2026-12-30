// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What an error effect must provide, and the per-axis helpers effects share.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"

namespace achilles::domain::error {

// The random stream every effect draws from.
using Rng = random::CounterRng;

// A three-axis value, such as a gyroscope's.
using Vec3 = math::Vector3<float>;

// Guarantees V is a value effects act on: a float or a Vec3.
template <typename V>
concept ErrorValueLike = std::same_as<V, float> || std::same_as<V, Vec3>;

// A component of a float: the float itself, whatever the axis.
//
// value: the value.
// Returns: value.
// Example: float gain = Component(params.error, axis);
inline float Component(float value, std::size_t /*axis*/) { return value; }

// Component `axis` of a Vec3.
//
// value: the value.
// axis: 0, 1 or 2.
// Returns: value[axis].
// Example: float gain = Component(params.error, axis);
inline float Component(const Vec3& value, std::size_t axis) {
  return value[axis];
}

// `fn` applied to a float's one component.
//
// Fn: callable as fn(component, axis) -> float.
// value: the value.
// fn: what to apply.
// Returns: fn(value, 0).
// Example: return MapComponents(value, [&](float c, std::size_t) { ... });
template <typename Fn>
float MapComponents(float value, const Fn& fn) {
  return fn(value, std::size_t{0});
}

// `fn` applied to each component of a Vec3.
//
// Fn: callable as fn(component, axis) -> float.
// value: the value.
// fn: what to apply.
// Returns: each component through fn.
// Example: return MapComponents(value, [&](float c, std::size_t axis) { ... });
template <typename Fn>
Vec3 MapComponents(const Vec3& value, const Fn& fn) {
  return {
      fn(value.X(), std::size_t{0}),
      fn(value.Y(), std::size_t{1}),
      fn(value.Z(), std::size_t{2})
  };
}

// Guarantees E is an error effect on V: default-constructible Params and
// State, State trivially copyable, and a static
// Apply(params, state, rng, dt, value) giving a V.
template <typename E, typename V>
concept EffectLike =
    ErrorValueLike<V> && std::is_trivially_copyable_v<typename E::State> &&
    std::is_default_constructible_v<typename E::State> &&
    std::is_default_constructible_v<typename E::Params> &&
    requires(
        const typename E::Params& params,
        typename E::State& state,
        Rng& rng,
        float dt,
        const V& value
    ) {
      { E::Apply(params, state, rng, dt, value) } -> std::same_as<V>;
    };

// The effects only an actuator has: ways its effort departs from the ideal
// that depend on how fast it's moving. Shaped like the ones above, with the
// rate added:
//   - static float Apply(const Params&, State&, Rng&, float dt, float rate,
//                        float value).
// `rate` is along the actuator's axis: rad/s for a torque, m/s for a force.
// `value` is whatever the kind is limiting, in whatever unit it commands. None
// of these is specific to a motor: a linear slide has a force-speed curve and
// friction too. Guarantees the same shape as EffectLike, on a float, with
// the rate added.
template <typename E>
concept RateEffectLike = std::is_trivially_copyable_v<typename E::State> &&
                         std::is_default_constructible_v<typename E::State> &&
                         std::is_default_constructible_v<typename E::Params> &&
                         requires(
                             const typename E::Params& params,
                             typename E::State& state,
                             Rng& rng,
                             float dt,
                             float rate,
                             float value
                         ) {
                           {
                             E::Apply(params, state, rng, dt, rate, value)
                           } -> std::same_as<float>;
                         };

}  // namespace achilles::domain::error
