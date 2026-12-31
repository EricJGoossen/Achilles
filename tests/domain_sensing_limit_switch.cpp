// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// LimitSwitch: pressed past its thresholds, with a real switch's travel and
// wiring.
#include <gtest/gtest.h>

#include "domain/attachment/attachment.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/limit_switch.hpp"
#include "domain/spatial/transform.hpp"

using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::math::Quaternion;
using achilles::domain::math::Vector3;
using achilles::domain::sensing::LimitSwitch;
using achilles::domain::sensing::SwitchReading;
using achilles::domain::sensing::SwitchState;
using achilles::domain::spatial::Transform;

namespace {

// Its reading with the joint turned `angle` about x and moved `travel` along
// it.
SwitchReading ReadAt(
    const LimitSwitch& home, SwitchState* state, float angle, float travel = 0
) {
  SwitchReading out;
  home.Read(
      AttachmentTick{0.002F},
      Transform<float>(
          Vector3<float>(travel, 0, 0),
          Quaternion<float>::Exp(Vector3<float>::UnitX() * angle)
      ),
      state,
      &out
  );
  return out;
}

}  // namespace

// Pressed at press_above; released only `hysteresis` back, so a joint resting
// at the threshold doesn't chatter.
TEST(LimitSwitch, PressesPastItsThresholdWithHysteresis) {
  LimitSwitch::Params params;
  params.press_above = 0.5F;
  params.hysteresis = 0.1F;
  const LimitSwitch home(AttachmentOptions{}, params);
  SwitchState state;
  EXPECT_FALSE(ReadAt(home, &state, 0.45F).pressed);
  EXPECT_TRUE(ReadAt(home, &state, 0.51F).pressed);
  EXPECT_TRUE(ReadAt(home, &state, 0.45F).pressed);  // within it: still held
  EXPECT_FALSE(ReadAt(home, &state, 0.39F).pressed);
}

// press_below alone presses only below it, and a normally closed switch
// reports the opposite.
TEST(LimitSwitch, PressesBelowAndInvertsWhenNormallyClosed) {
  LimitSwitch::Params params;
  params.press_below = -0.2F;
  params.normally_closed = true;
  const LimitSwitch home(AttachmentOptions{}, params);
  SwitchState state;
  EXPECT_TRUE(ReadAt(home, &state, 0.0F).pressed);
  EXPECT_FALSE(ReadAt(home, &state, -0.3F).pressed);
}

// A linear switch thresholds travel along its axis, not rotation, whatever the
// axis's length; its bias moves where it presses.
TEST(LimitSwitch, LinearThresholdsTravelThroughItsError) {
  LimitSwitch::Params params;
  params.axis = Vector3<float>(2.0F, 0.0F, 0.0F);
  params.motion = LimitSwitch::Motion::kLinear;
  params.press_above = 0.1F;
  params.position_error.bias.bias = 0.02F;
  const LimitSwitch home(AttachmentOptions{}, params);
  SwitchState state;
  EXPECT_FALSE(ReadAt(home, &state, 1.0F, 0.07F).pressed);
  const SwitchReading reading = ReadAt(home, &state, 1.0F, 0.09F);
  EXPECT_TRUE(reading.pressed);
  EXPECT_NEAR(reading.position, 0.11F, 1e-6F);
}

// Each setting it can't work with is refused, by name, before it's built.
TEST(LimitSwitch, RefusesParamsItCantUse) {
  LimitSwitch::Params params;
  EXPECT_TRUE(LimitSwitch::WhyInvalid(params).has_value());  // no threshold
  params.press_above = 0.5F;
  EXPECT_FALSE(LimitSwitch::WhyInvalid(params).has_value());
  params.hysteresis = -0.1F;
  EXPECT_TRUE(LimitSwitch::WhyInvalid(params).has_value());
  params.hysteresis = 0.0F;
  params.axis = Vector3<float>(0.0F, 0.0F, 0.0F);
  EXPECT_TRUE(LimitSwitch::WhyInvalid(params).has_value());
}

// Building one from params WhyInvalid rejects is a developer bug.
TEST(LimitSwitch, DiesOnInvalidParams) {
  EXPECT_DEATH(
      LimitSwitch(AttachmentOptions{}, LimitSwitch::Params{}), "invalid params"
  );
}
