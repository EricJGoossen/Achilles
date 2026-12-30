// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Exact sensors, one per sim quantity.

#pragma once

#include <string_view>
#include <tuple>

#include "domain/sensing/sensor.hpp"

namespace achilles::domain::sensing {

// An ideal sensor: reports one sim quantity exactly, with no error -- ground
// truth, for logging, for checking a real sensor model against, or for a
// controller that's allowed to cheat. Its output is the quantity's own value,
// and it's attached in an .arow under the quantity's own kName.
// Example: sim.Sensor<truth::WorldTransform>("chassis_pose").Read().value;
template <typename Quantity>
class TruthSensor : public Sensor<
                        TruthSensor<Quantity>,
                        SimInputs<Quantity>,
                        NoState,
                        typename Quantity::Value> {
  using Base = Sensor<
      TruthSensor<Quantity>,
      SimInputs<Quantity>,
      NoState,
      typename Quantity::Value>;

 public:
  using Value = typename Quantity::Value;
  static constexpr std::string_view kListName =
      Quantity::kName;  // its .arow kind

  TruthSensor() = default;
  // Nothing to set beyond what every attachment has.
  // Example: TruthSensor<Q>::Params{}
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  // A truth sensor with `options`.
  //
  // options: its period.
  // Example: truth::JointVelocity rate(AttachmentOptions{});
  explicit TruthSensor(AttachmentOptions options) : Base(options) {}
  // The same, from its (empty) settings, as every kind is built.
  //
  // options: its period.
  // Example: truth::JointVelocity rate(options, {});
  TruthSensor(AttachmentOptions options, const Params& /*params*/)
      : Base(options) {}

  // One sample: the quantity, exactly.
  //
  // truth: the quantity's value.
  // out: (out) the reading.
  // Example: sensor.Read(tick, value, nullptr, &out);
  void Read(
      const AttachmentTick& /*tick*/,
      const Value& truth,
      NoState* /*state*/,
      Value* out
  ) const {
    *out = truth;
  }

  // Starts from the quantity's own initial value, so it's valid from Init.
  //
  // truth: the quantity's value at Init.
  // out: (out) the first reading.
  // Example: sensor.InitializeOutput(tick, value, &out);
  void InitializeOutput(
      const AttachmentTick& /*tick*/, const Value& truth, Value* out
  ) const {
    *out = truth;
  }
};

// The truth sensors, by what they read.
namespace truth {

// Exactly q.
using JointPosition = TruthSensor<quantity::JointPosition>;
// Exactly qd.
using JointVelocity = TruthSensor<quantity::JointVelocity>;
// Exactly qdd.
using JointAcceleration = TruthSensor<quantity::JointAcceleration>;
// Exactly the body's pose in world.
using WorldTransform = TruthSensor<quantity::WorldTransform>;
// Exactly the body's spatial velocity.
using SpatialVelocity = TruthSensor<quantity::SpatialVelocity>;
// Exactly the body's spatial acceleration.
using SpatialAcceleration = TruthSensor<quantity::SpatialAcceleration>;

}  // namespace truth

}  // namespace achilles::domain::sensing
