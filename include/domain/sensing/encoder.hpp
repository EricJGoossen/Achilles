// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A joint encoder.

#pragma once

#include <cassert>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/error/error_model.hpp"
#include "domain/error/loss_model.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"

namespace achilles::domain::sensing {

// One encoder sample: the joint's position along the encoder's axis and its
// rate.
// Example: float angle = sim.Sensor<Encoder>("wheel").Read().value.position;
struct EncoderReading {
  float position = 0.0F;  // rad rotary, m linear
  float velocity = 0.0F;  // rad/s rotary, m/s linear
};

// What an encoder keeps between samples: its error models' state and, for a
// multi-turn rotary encoder, the unwrapped angle so far.
// Example: EncoderState state;
struct EncoderState {
  domain::error::ErrorModel<float>::State position_error;  // its state
  domain::error::ErrorModel<float>::State velocity_error;  // its state
  float last_angle = 0.0F;  // the last sample's wrapped angle, rad
  float unwrapped = 0.0F;   // the total since Init, rad
  bool started = false;     // whether it has a first sample
};

// A joint encoder: its mount joint's motion along one axis of the joint's own
// frame -- the rotation about it (rotary) or translation along it (linear).
// Position comes from the joint's displacement, velocity from its generalized
// velocity through S, each through its own error model. Counts are the
// position model's resolution (2 pi / counts per revolution); single-turn
// reads (-pi, pi], multi-turn the unwrapped total since Init.
// Example: sim.Sensor<Encoder>("left_wheel").Read().value.velocity;  // rad/s
class Encoder : public Sensor<
                    Encoder,
                    SimInputs<
                        quantity::JointPosition,
                        quantity::JointVelocity,
                        quantity::JointSubspace>,
                    EncoderState,
                    EncoderReading> {
 public:
  using Position = quantity::JointPosition::Value;
  using Velocity = quantity::JointVelocity::Value;
  using Subspace = quantity::JointSubspace::Value;

  static constexpr std::string_view kListName = "encoder";  // its .arow kind

  // What it measures along its axis.
  enum class Motion : std::uint8_t {
    kRotary,  // the rotation about the axis
    kLinear,  // the translation along it
  };

  // Its settings.
  // Example: Encoder::Params{.axis = Vector3<float>::UnitZ()}
  struct Params {
    // In the joint's own frame; any nonzero length.
    domain::math::Vector3<float> axis = domain::math::Vector3<float>::UnitX();
    Motion motion = Motion::kRotary;  // rotary or linear
    bool multi_turn = true;  // rotary: unwrapped, or wrapped to (-pi, pi]
    domain::error::ErrorModel<float>::Params position_error;  // its error
    domain::error::ErrorModel<float>::Params velocity_error;  // its error
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::Setting{"axis", &Params::axis},
      setting::FlagChoice{
          "linear", &Params::motion, Motion::kLinear, Motion::kRotary
      },
      setting::Setting{"multi_turn", &Params::multi_turn},
      setting::SettingGroup{"position_", &Params::position_error},
      setting::SettingGroup{"velocity_", &Params::velocity_error},
  };

  // What's wrong with `params` -- a zero axis -- or nothing.
  //
  // params: its settings.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = Encoder::WhyInvalid(params)) { throw ...; }
  static std::optional<std::string> WhyInvalid(const Params& params) {
    if (params.axis.Norm() <= 0.0F) {
      return "Encoder: the axis must be nonzero.";
    }
    return std::nullopt;
  }

  Encoder() = default;
  // An encoder from its settings, its axis normalized.
  //
  // options: its period.
  // params: its axis, motion and error models.
  // Requires: WhyInvalid(params) is empty.
  // Example: Encoder wheel(AttachmentOptions{}, Encoder::Params{});
  Encoder(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {
    assert(!WhyInvalid(params_) && "Encoder: invalid params.");
    params_.axis = params_.axis.Normalize();
  }

  // One sample: the joint's position and rate along the axis, each through its
  // error model.
  //
  // tick: this tick, keying its noise.
  // q: the joint's pose.
  // qd: the joint's generalized velocity.
  // subspace: the joint's S.
  // state: (out) its error models and unwrapping.
  // out: (out) the reading: rad and rad/s rotary, m and m/s linear.
  // Example: encoder.Read(tick, q, qd, s, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Position& q,
      const Velocity& qd,
      const Subspace& subspace,
      EncoderState* state,
      EncoderReading* out
  ) const {
    const auto rates = subspace * qd;
    const bool rotary = params_.motion == Motion::kRotary;
    const float position =
        rotary ? Angle(q, state) : q.Translation().Dot(params_.axis);
    const float velocity = rotary ? rates.Angular().Dot(params_.axis)
                                  : rates.Linear().Dot(params_.axis);

    domain::random::CounterRng rng(tick.stream, tick.tick);
    out->position = domain::error::ErrorModel<float>::Apply(
        params_.position_error, state->position_error, rng, tick.dt, position
    );
    out->velocity = domain::error::ErrorModel<float>::Apply(
        params_.velocity_error, state->velocity_error, rng, tick.dt, velocity
    );
  }

 private:
  // The rotation about the axis; unwrapped across samples when multi-turn.
  //
  // q: the joint's pose.
  // state: (out) the unwrapping so far.
  // Returns: the angle, in rad.
  // Example: float position = Angle(q, state);
  float Angle(const Position& q, EncoderState* state) const {
    const float angle = q.Rotation().AngleAbout(params_.axis);
    if (!params_.multi_turn) {
      return angle;
    }
    if (!state->started) {
      state->started = true;
      state->unwrapped = angle;
    } else {
      float step = angle - state->last_angle;
      constexpr float kPi = std::numbers::pi_v<float>;
      if (step > kPi) {
        step -= 2.0F * kPi;
      } else if (step < -kPi) {
        step += 2.0F * kPi;
      }
      state->unwrapped += step;
    }
    state->last_angle = angle;
    return state->unwrapped;
  }

  Params params_;  // its settings, axis normalized
};

}  // namespace achilles::domain::sensing
