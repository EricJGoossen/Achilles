// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What the mechanism takes out of an effort on its way to the load.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "domain/error/coulomb_friction.hpp"
#include "domain/error/effect_contract.hpp"
#include "domain/error/speed_curve.hpp"
#include "domain/error/transmission_loss.hpp"
#include "domain/error/viscous_friction.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"

namespace achilles::domain::error {

// What the mechanism takes out of an effort on its way to the load: friction,
// then the transmission's loss. Every stage defaults to off.
// Example: auto v = LossModel::Apply(params, state, rng, dt, rate, value);
struct LossModel {
  // Its settings: every stage defaults to off.
  // Example: LossModel::Params{.viscous = {.coefficient = 0.01F}}
  struct Params {
    ViscousFriction::Params viscous{};  // drag proportional to rate
    CoulombFriction::Params coulomb{};  // constant drag against the motion
    TransmissionLoss::Params transmission{};  // the transmission's loss
  };
  // What it keeps between samples: each stage's own state.
  struct State {
    ViscousFriction::State viscous{};        // drag proportional to rate
    CoulombFriction::State coulomb{};        // constant drag against the motion
    TransmissionLoss::State transmission{};  // the transmission's loss
  };

  // One sample through the effect.
  //
  // params: its settings.
  // state: (out) what it keeps between samples.
  // rng: the attachment's random stream for this sample.
  // dt: the time since the last sample, in s.
  // rate: the actuator's rate along its axis: rad/s for a torque, m/s for a
  // force. value: the value coming in. Returns: the effort that reaches the
  // load. Example: v = LossModel::Apply(params, state, rng, dt, rate, v);
  static float Apply(
      const Params& params,
      State& state,
      Rng& rng,
      float dt,
      float rate,
      float value
  ) {
    float effort = ViscousFriction::Apply(
        params.viscous, state.viscous, rng, dt, rate, value
    );
    effort = CoulombFriction::Apply(
        params.coulomb, state.coulomb, rng, dt, rate, effort
    );
    return TransmissionLoss::Apply(
        params.transmission, state.transmission, rng, dt, rate, effort
    );
  }
};

static_assert(RateEffectLike<LossModel>);

}  // namespace achilles::domain::error
