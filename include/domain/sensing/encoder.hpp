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

// One encoder sample: the joint's position along the encoder's axis
// (radians for a rotary encoder, meters for a linear one) and its rate.
struct EncoderReading {
  float position = 0.0F;
  float velocity = 0.0F;
};

// What an encoder remembers: its error models' state, and -- for a
// multi-turn rotary encoder -- the unwrapped angle so far.
struct EncoderState {
  domain::error::ErrorModel<float>::State position_error;
  domain::error::ErrorModel<float>::State velocity_error;
  float last_angle = 0.0F;
  float unwrapped = 0.0F;
  bool started = false;
};

// A joint encoder: measures its mount joint's motion along one axis of the
// joint's own frame -- the rotation about it (rotary) or the translation
// along it (linear). Position comes from the joint's displacement, velocity
// from its generalized velocity mapped through S; both then go through
// their own error model. A rotary encoder's counts are the position
// model's resolution (2*pi / counts-per-revolution); a single-turn one
// reports (-pi, pi], a multi-turn one the unwrapped total since Init. A
// real drive usually differentiates counts for velocity -- model that with
// the velocity model's noise, resolution and latency.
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

  static constexpr std::string_view kListName = "encoder";

  enum class Motion : std::uint8_t { kRotary, kLinear };

  struct Params {
    // In the joint's own frame; any nonzero length.
    domain::math::Vector3<float> axis = domain::math::Vector3<float>::UnitX();
    Motion motion = Motion::kRotary;
    bool multi_turn = true;
    domain::error::ErrorModel<float>::Params position_error;
    domain::error::ErrorModel<float>::Params velocity_error;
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
  static std::optional<std::string> WhyInvalid(const Params& params) {
    if (params.axis.Norm() <= 0.0F) {
      return "Encoder: the axis must be nonzero.";
    }
    return std::nullopt;
  }

  Encoder() = default;
  // Throws std::invalid_argument for a zero axis.
  Encoder(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {
    assert(!WhyInvalid(params_) && "Encoder: invalid params.");
    params_.axis = params_.axis.Normalize();
  }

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

  Params params_;
};

}  // namespace achilles::domain::sensing
