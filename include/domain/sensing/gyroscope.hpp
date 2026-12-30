// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A three-axis rate gyroscope.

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

// A three-axis rate gyroscope: the body's angular velocity, in the sensor's
// axes. Angular velocity is the same everywhere on a rigid body, so only the
// mount's rotation matters. Its error model carries the usual gyro terms:
// turn-on bias, scale error, rate random walk, angle random walk, range and
// resolution.
// Example: sim.Sensor<Gyroscope>("imu_gyro").Read().value;  // rad/s
class Gyroscope : public Sensor<
                      Gyroscope,
                      SimInputs<quantity::SpatialVelocity>,
                      domain::error::ErrorModel<domain::error::Vec3>::State,
                      domain::error::Vec3> {
 public:
  using ErrorModel = domain::error::ErrorModel<domain::error::Vec3>;
  using Velocity = quantity::SpatialVelocity::Value;

  static constexpr std::string_view kListName = "gyroscope";  // its .arow kind

  // Its settings.
  // Example: Gyroscope::Params{.error = {.bias = {.bias = Vec3(0.01F, 0, 0)}}}
  struct Params {
    // The inverse of where the sensor sits on its body (its `mount`, a pose
    // in the body's frame): carries the body's motion into the sensor's.
    domain::spatial::Transform<float> sensor_from_body;
    ErrorModel::Params error;  // its error, per axis, rad/s
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::sensor_from_body, true},
      setting::SettingGroup{"", &Params::error},
  };

  Gyroscope() = default;
  // A gyroscope from its settings.
  //
  // options: its period.
  // params: its mount and error model.
  // Example: Gyroscope gyro(AttachmentOptions{}, Gyroscope::Params{});
  Gyroscope(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {}

  // One sample: the body's angular velocity, carried into the sensor's axes,
  // through its error model.
  //
  // tick: this tick, keying its noise.
  // velocity: the body's spatial velocity, in its own frame.
  // error: (out) its error model's state.
  // out: (out) the reading, in rad/s.
  // Example: gyro.Read(tick, v, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Velocity& velocity,
      ErrorModel::State* error,
      domain::error::Vec3* out
  ) const {
    domain::random::CounterRng rng(tick.stream, tick.tick);
    *out = ErrorModel::Apply(
        params_.error,
        *error,
        rng,
        tick.dt,
        params_.sensor_from_body.Apply(velocity).Angular()
    );
  }

 private:
  Params params_;  // its settings
};

}  // namespace achilles::domain::sensing
