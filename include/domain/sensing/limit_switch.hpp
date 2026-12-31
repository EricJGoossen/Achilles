// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A limit switch or beam break on a joint.

#pragma once

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/error/error_model.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"

namespace achilles::domain::sensing {

// One switch sample: what it reports, and the position it thresholded.
// Example: bool home = sim.Sensor<LimitSwitch>("home").Read().value.pressed;
struct SwitchReading {
  float position = 0.0F;  // rad rotary, m linear, error included
  bool pressed = false;   // inverted when normally closed
};

// What a switch keeps between samples.
// Example: SwitchState state;
struct SwitchState {
  domain::error::ErrorModel<float>::State error;  // its position error's
  bool pressed = false;  // whether it was pressed, for hysteresis
};

// A limit switch or beam break on its mount joint: pressed while the joint's
// position along one axis of its own frame -- the rotation about it (rotary) or
// translation along it (linear) -- is at or past press_above, or at or below
// press_below. Once pressed it releases only `hysteresis` back, as a real
// switch's travel does. Its position error (prefix position_) models a switch
// mounted off its nominal point (bias), chatter (noise) and debounce (latency).
// Example: sim.Sensor<LimitSwitch>("home").Read().value.pressed;
class LimitSwitch : public Sensor<
                        LimitSwitch,
                        SimInputs<quantity::JointPosition>,
                        SwitchState,
                        SwitchReading> {
 public:
  using Position = quantity::JointPosition::Value;

  static constexpr std::string_view kListName = "switch";  // its .arow kind

  // What it measures along its axis.
  enum class Motion : std::uint8_t {
    kRotary,  // the rotation about the axis
    kLinear,  // the translation along it
  };

  // A threshold that isn't there: no position is at or past NaN.
  static constexpr float kNoThreshold = std::numeric_limits<float>::quiet_NaN();

  // Its settings.
  // Example: LimitSwitch::Params{.press_above = 0.5F, .hysteresis = 0.01F}
  struct Params {
    // In the joint's own frame; any nonzero length.
    domain::math::Vector3<float> axis = domain::math::Vector3<float>::UnitX();
    Motion motion = Motion::kRotary;   // rotary or linear
    float press_above = kNoThreshold;  // pressed at or past this, rad or m
    float press_below = kNoThreshold;  // pressed at or below this, rad or m
    float hysteresis = 0.0F;           // how far back it releases, rad or m
    bool normally_closed = false;      // reports the opposite
    domain::error::ErrorModel<float>::Params position_error;  // its error
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::Setting{"axis", &Params::axis},
      setting::FlagChoice{
          "linear", &Params::motion, Motion::kLinear, Motion::kRotary
      },
      setting::Setting{"press_above", &Params::press_above},
      setting::Setting{"press_below", &Params::press_below},
      setting::Setting{"hysteresis", &Params::hysteresis},
      setting::Setting{"normally_closed", &Params::normally_closed},
      setting::SettingGroup{"position_", &Params::position_error},
  };

  // What's wrong with `params` -- a zero axis, no threshold, or a negative
  // hysteresis -- or nothing.
  //
  // params: its settings.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = LimitSwitch::WhyInvalid(params)) { throw ...; }
  static std::optional<std::string> WhyInvalid(const Params& params) {
    if (params.axis.Norm() <= 0.0F) {
      return "LimitSwitch: the axis must be nonzero.";
    }
    if (std::isnan(params.press_above) && std::isnan(params.press_below)) {
      return "LimitSwitch: needs press_above, press_below, or both.";
    }
    if (params.hysteresis < 0.0F) {
      return "LimitSwitch: hysteresis must not be negative.";
    }
    return std::nullopt;
  }

  LimitSwitch() = default;
  // A switch from its settings, its axis normalized.
  //
  // options: its period.
  // params: its axis, thresholds and error model.
  // Requires: WhyInvalid(params) is empty.
  // Example: LimitSwitch home(AttachmentOptions{}, params);
  LimitSwitch(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {
    assert(!WhyInvalid(params_) && "LimitSwitch: invalid params.");
    params_.axis = params_.axis.Normalize();
  }

  // One sample: the joint's position along the axis, through its error model,
  // against the thresholds.
  //
  // tick: this tick, keying its noise.
  // q: the joint's pose.
  // state: (out) its error model, and whether it's pressed.
  // out: (out) the reading.
  // Example: home.Read(tick, q, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Position& q,
      SwitchState* state,
      SwitchReading* out
  ) const {
    const float truth = params_.motion == Motion::kLinear
                            ? q.Translation().Dot(params_.axis)
                            : q.Rotation().AngleAbout(params_.axis);
    domain::random::CounterRng rng(tick.stream, tick.tick);
    const float position = domain::error::ErrorModel<float>::Apply(
        params_.position_error, state->error, rng, tick.dt, truth
    );
    const float slack = state->pressed ? params_.hysteresis : 0.0F;
    const bool pressed = position >= params_.press_above - slack ||
                         position <= params_.press_below + slack;
    state->pressed = pressed;
    out->position = position;
    out->pressed = pressed != params_.normally_closed;
  }

 private:
  Params params_;  // its settings, axis normalized
};

}  // namespace achilles::domain::sensing
