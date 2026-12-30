// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A three-axis magnetometer.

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

// A three-axis magnetometer: a fixed world magnetic field, seen in the
// sensor's axes -- the heading reference of a 9-axis IMU. Its error model's
// bias is hard-iron distortion and its scale error soft-iron (axis-aligned),
// plus noise, range and resolution.
// Example: sim.Sensor<Magnetometer>("compass").Read().value;  // gauss
class Magnetometer : public Sensor<
                         Magnetometer,
                         SimInputs<quantity::WorldTransform>,
                         domain::error::ErrorModel<domain::error::Vec3>::State,
                         domain::error::Vec3> {
 public:
  using ErrorModel = domain::error::ErrorModel<domain::error::Vec3>;
  using Pose = quantity::WorldTransform::Value;

  static constexpr std::string_view kListName =
      "magnetometer";  // its .arow kind

  // Its settings.
  // Example: Magnetometer::Params{.world_field = Vec3(0.2F, 0.0F, -0.45F)}
  struct Params {
    // The inverse of where the sensor sits on its body (its `mount`, a pose
    // in the body's frame); only its rotation matters for a field.
    domain::spatial::Transform<float> sensor_from_body;
    // The field in world axes, any unit (gauss by convention): a typical
    // mid-latitude field, +x north, z up.
    domain::error::Vec3 world_field{0.2F, 0.0F, -0.45F};
    ErrorModel::Params error;  // its error, per axis, in the field's unit
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::sensor_from_body, true},
      setting::Setting{"world_field", &Params::world_field},
      setting::SettingGroup{"", &Params::error},
  };

  Magnetometer() = default;
  // A magnetometer from its settings.
  //
  // options: its period.
  // params: its mount, the world's field and its error model.
  // Example: Magnetometer mag(AttachmentOptions{}, Magnetometer::Params{});
  Magnetometer(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {}

  // One sample: the world field carried into the sensor's axes, through its
  // error model.
  //
  // tick: this tick, keying its noise.
  // pose: the body's pose in world.
  // error: (out) its error model's state.
  // out: (out) the reading, in the field's unit.
  // Example: mag.Read(tick, pose, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Pose& pose,
      ErrorModel::State* error,
      domain::error::Vec3* out
  ) const {
    // The pose is world-from-body, so its rotation's inverse takes a world
    // vector into body axes.
    const domain::error::Vec3 body_field =
        pose.Rotation().Conjugate().Rotate(params_.world_field);
    domain::random::CounterRng rng(tick.stream, tick.tick);
    *out = ErrorModel::Apply(
        params_.error,
        *error,
        rng,
        tick.dt,
        params_.sensor_from_body.Rotation().Rotate(body_field)
    );
  }

 private:
  Params params_;  // its settings
};

}  // namespace achilles::domain::sensing
