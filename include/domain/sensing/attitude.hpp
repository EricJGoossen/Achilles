// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An IMU's fused attitude estimate.

#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>
#include <tuple>

#include "domain/error/error_model.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::domain::sensing {

// The orientation an IMU's on-board fusion reports, as Z-Y-X Euler angles of
// the sensor's axes in the world's: roll about x, pitch about y and yaw about
// z, each in (-pi, pi], pitch in [-pi/2, pi/2]. It reads its body's world pose,
// so what it models is the estimator's output, not the gyro behind it: its
// error model is the estimate's, per angle before wrapping -- misalignment
// (bias), heading drift (bias_instability), jitter, resolution and latency.
// Example: sim.Sensor<Attitude>("turret_imu").Read().value.Z();  // yaw, rad
class Attitude : public Sensor<
                     Attitude,
                     SimInputs<quantity::WorldTransform>,
                     domain::error::ErrorModel<domain::error::Vec3>::State,
                     domain::error::Vec3> {
 public:
  using ErrorModel = domain::error::ErrorModel<domain::error::Vec3>;
  using Pose = quantity::WorldTransform::Value;

  static constexpr std::string_view kListName = "attitude";  // its .arow kind

  // Its settings.
  // Example: Attitude::Params{.error = {.bias = {.bias = Vec3(0, 0, 0.01F)}}}
  struct Params {
    // Where the sensor sits on its body: a pose in the body's frame.
    domain::spatial::Transform<float> body_from_sensor;
    ErrorModel::Params error;  // its error, per angle, rad
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::body_from_sensor, false},
      setting::SettingGroup{"", &Params::error},
  };

  Attitude() = default;
  // An attitude estimate from its settings.
  //
  // options: its period.
  // params: its mount and error model.
  // Example: Attitude imu(AttachmentOptions{}, Attitude::Params{});
  Attitude(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {}

  // A rotation as Z-Y-X Euler angles: q = Rz(yaw) Ry(pitch) Rx(roll).
  //
  // q: the rotation, of any nonzero length.
  // Returns: (roll, pitch, yaw), in rad.
  // Example: auto rpy = Attitude::EulerZyx(world_from_sensor.Rotation());
  static domain::error::Vec3 EulerZyx(const math::Quaternion<float>& q) {
    const auto r = q.Normalize().ToRotationMatrix();
    const float pitch = std::asin(std::clamp(-r(2, 0), -1.0F, 1.0F));
    const float roll = std::atan2(r(2, 1), r(2, 2));
    const float yaw = std::atan2(r(1, 0), r(0, 0));
    return {roll, pitch, yaw};
  }

  // One sample: the sensor's angles in the world, through its error model,
  // each wrapped to (-pi, pi].
  //
  // tick: this tick, keying its noise.
  // pose: its body's pose in world.
  // error: (out) its error model's state.
  // out: (out) the reading, (roll, pitch, yaw) in rad.
  // Example: attitude.Read(tick, pose, &state, &out);
  void Read(
      const AttachmentTick& tick,
      const Pose& pose,
      ErrorModel::State* error,
      domain::error::Vec3* out
  ) const {
    const domain::error::Vec3 truth =
        EulerZyx((pose * params_.body_from_sensor).Rotation());
    domain::random::CounterRng rng(tick.stream, tick.tick);
    const domain::error::Vec3 measured =
        ErrorModel::Apply(params_.error, *error, rng, tick.dt, truth);
    *out = {Wrap(measured.X()), Wrap(measured.Y()), Wrap(measured.Z())};
  }

 private:
  // An angle's equal in (-pi, pi].
  //
  // angle: the angle, in rad.
  // Returns: it, less whole turns.
  // Example: float yaw = Wrap(measured.Z());
  static float Wrap(float angle) {
    constexpr float kPi = std::numbers::pi_v<float>;
    const float wrapped = std::remainder(angle, 2.0F * kPi);
    return wrapped <= -kPi ? wrapped + (2.0F * kPi) : wrapped;
  }

  Params params_;  // its settings
};

}  // namespace achilles::domain::sensing
