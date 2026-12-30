// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A three-axis accelerometer.

#pragma once

#include <cassert>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/error/error_model.hpp"
#include "domain/error/loss_model.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::domain::sensing {

// A three-axis accelerometer: specific force at its mount point, in its own
// axes -- that point's acceleration minus gravity, so at rest it reads +g up.
// ABA's body acceleration already starts from -gravity, so it is specific
// force at the body origin; carried to the sensor, its linear part plus
// omega x v is specific force there. Its error model carries bias, scale
// error, bias instability, velocity random walk, range and resolution.
// Example: sim.Sensor<Accelerometer>("imu_accel").Read().value;  // m/s^2
class Accelerometer
    : public Sensor<
          Accelerometer,
          SimInputs<quantity::SpatialVelocity, quantity::SpatialAcceleration>,
          domain::error::ErrorModel<domain::error::Vec3>::State,
          domain::error::Vec3> {
 public:
  using ErrorModel = domain::error::ErrorModel<domain::error::Vec3>;
  using Velocity = quantity::SpatialVelocity::Value;
  using Acceleration = quantity::SpatialAcceleration::Value;

  static constexpr std::string_view kListName =
      "accelerometer";  // its .arow kind

  // Its settings.
  // Example: Accelerometer::Params{.error = {.noise = {.density = 0.002F}}}
  struct Params {
    // The inverse of where the sensor sits on its body (its `mount`, a pose
    // in the body's frame): carries the body's motion into the sensor's.
    domain::spatial::Transform<float> sensor_from_body;
    ErrorModel::Params error;  // its error, per axis, m/s^2
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::sensor_from_body, true},
      setting::SettingGroup{"", &Params::error},
  };

  Accelerometer() = default;
  // An accelerometer from its settings.
  //
  // options: its period.
  // params: its mount and error model.
  // Example: Accelerometer accel(AttachmentOptions{}, Accelerometer::Params{});
  Accelerometer(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {}

  // One sample: specific force at the sensor, in its axes, through its error
  // model.
  //
  // tick: this tick, keying its noise.
  // velocity: the body's spatial velocity, in its own frame.
  // acceleration: the body's spatial acceleration, in its own frame.
  // error: (out) its error model's state.
  // out: (out) the reading, in m/s^2.
  // Example: accel.Read(tick, v, a, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Velocity& velocity,
      const Acceleration& acceleration,
      ErrorModel::State* error,
      domain::error::Vec3* out
  ) const {
    const auto v = params_.sensor_from_body.Apply(velocity);
    const auto a = params_.sensor_from_body.Apply(acceleration);
    const domain::error::Vec3 specific_force =
        a.Linear() + v.Angular().Cross(v.Linear());
    domain::random::CounterRng rng(tick.stream, tick.tick);
    *out =
        ErrorModel::Apply(params_.error, *error, rng, tick.dt, specific_force);
  }

 private:
  Params params_;  // its settings
};

}  // namespace achilles::domain::sensing
