// Exact sensors, one per sim quantity.

#pragma once

#include <string_view>
#include <tuple>

#include "domain/sensing/sensor.hpp"

namespace achilles::domain::sensing {

// An ideal sensor: reports one sim quantity exactly, with no error -- ground
// truth, for logging, for checking a real sensor model against, or for a
// controller that's allowed to cheat. Output is the quantity's own value (e.g.
// Transform<float> for a world transform), and it's attached in an .arow under
// the quantity's own name (its kName).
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
  static constexpr std::string_view kListName = Quantity::kName;

  TruthSensor() = default;
  // Nothing to set beyond what every attachment has.
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  explicit TruthSensor(AttachmentOptions options) : Base(options) {}
  TruthSensor(AttachmentOptions options, const Params& /*params*/)
      : Base(options) {}

  void Read(
      const AttachmentTick& /*tick*/,
      const Value& truth,
      NoState* /*state*/,
      Value* out
  ) const {
    *out = truth;
  }

  // Starts from the quantity's own initial value.
  void InitializeOutput(
      const AttachmentTick& /*tick*/, const Value& truth, Value* out
  ) const {
    *out = truth;
  }
};

// The truth sensors, by what they read.
namespace truth {

using JointPosition = TruthSensor<quantity::JointPosition>;
using JointVelocity = TruthSensor<quantity::JointVelocity>;
using JointAcceleration = TruthSensor<quantity::JointAcceleration>;
using WorldTransform = TruthSensor<quantity::WorldTransform>;
using SpatialVelocity = TruthSensor<quantity::SpatialVelocity>;
using SpatialAcceleration = TruthSensor<quantity::SpatialAcceleration>;

}  // namespace truth

}  // namespace achilles::domain::sensing
