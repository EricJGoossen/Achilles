// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Attitude: an IMU's fused orientation, against rotations built from known
// angles.
#include <gtest/gtest.h>

#include <numbers>

#include "domain/attachment/attachment.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/attitude.hpp"
#include "domain/spatial/transform.hpp"

using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::math::Quaternion;
using achilles::domain::math::Vector3;
using achilles::domain::sensing::Attitude;
using achilles::domain::spatial::Transform;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

Quaternion<float> About(const Vector3<float>& axis, float angle) {
  return Quaternion<float>::Exp(axis * angle);
}

// A pose yawed by `angle` at the origin.
Transform<float> Yawed(float angle) {
  return {Vector3<float>(0, 0, 0), About(Vector3<float>::UnitZ(), angle)};
}

Vector3<float> ReadAt(
    const Attitude::Params& params, const Transform<float>& pose
) {
  const Attitude sensor(AttachmentOptions{}, params);
  Attitude::ErrorModel::State state;
  Vector3<float> out;
  sensor.Read(AttachmentTick{0.002F}, pose, &state, &out);
  return out;
}

}  // namespace

// Z-Y-X: world_from_sensor = Rz(yaw) Ry(pitch) Rx(roll), read straight back;
// where the body is doesn't matter.
TEST(Attitude, ReadsZyxEulerAngles) {
  const Quaternion<float> q = About(Vector3<float>::UnitZ(), 2.5F) *
                              About(Vector3<float>::UnitY(), -0.4F) *
                              About(Vector3<float>::UnitX(), 0.3F);
  const auto rpy = ReadAt({}, Transform<float>(Vector3<float>(1, 2, 3), q));
  EXPECT_NEAR(rpy.X(), 0.3F, 1e-5F);
  EXPECT_NEAR(rpy.Y(), -0.4F, 1e-5F);
  EXPECT_NEAR(rpy.Z(), 2.5F, 1e-5F);
}

// The mount turns the sensor on its body: a body yawed 2 rad carrying a
// sensor yawed 2 more reads 4, wrapped into (-pi, pi].
TEST(Attitude, ComposesTheMountAndWraps) {
  Attitude::Params params;
  params.body_from_sensor = Yawed(2.0F);
  EXPECT_NEAR(ReadAt(params, Yawed(2.0F)).Z(), 4.0F - (2.0F * kPi), 1e-5F);
}

// A bias moves the estimate, and the result still wraps: a firmware reading
// it never sees an angle past pi.
TEST(Attitude, ItsErrorModelActsOnTheAngles) {
  Attitude::Params params;
  params.error.bias.bias = Vector3<float>(0.0F, 0.0F, 0.5F);
  EXPECT_NEAR(ReadAt(params, Yawed(3.0F)).Z(), 3.5F - (2.0F * kPi), 1e-5F);
}
