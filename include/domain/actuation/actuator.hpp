// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every actuator kind is written in.
// Doc: docs/code/domain_actuation_actuator.md

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "domain/attachment/attachment.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"
#include "util/tmp.hpp"

namespace achilles::domain::actuation {

// What a kind is written in, from the attachment layer.
using attachment::AttachmentOptions;
using attachment::AttachmentTick;
using attachment::NoState;
using attachment::SimInputs;
namespace quantity = attachment::quantity;

using attachment::EffortKind;
using attachment::FirstSpatialRow;

// Below this an axis counts as zero, and a coordinate's weight as no coupling,
// so float noise from an axis meant to be orthogonal to a joint's freedom
// leaves no near-zero term behind.
inline constexpr float kNegligibleWeight = 1e-6F;

// The base every actuator kind derives from (CRTP), the mirror of Sensor.
// Inputs are the SimInputs it reads at its joint; StateT what it keeps
// between updates; CommandT what a caller sends; OutputT one update, with a
// float `effort`. The derived class is the instance's configuration, stored
// whole. Drive runs before anything integrates, only when due; putting the
// effort on the joint along the axis is every actuator's (AddEffort). No
// virtuals.
// Example:
//   static constexpr std::string_view kListName = "...";
//   static constexpr EffortKind kEffort = ...;
//   struct Params { ... };
//   static constexpr auto kSettings = std::tuple{...};
//   static std::optional<std::string> WhyInvalid(const Params&);  // optional
//   void Drive(const AttachmentTick&, const Input&..., CommandT*, StateT*,
//              OutputT*) const;
//   void Initialize(const AttachmentTick&, StateT*) const;        // optional
template <
    typename Derived,
    typename Inputs,
    typename StateT,
    typename CommandT,
    typename OutputT>
class Actuator;

// The Actuator base for a kind reading Inputs... (see the declaration above).
// Example: class DcMotor : public Actuator<DcMotor, SimInputs<...>, ...> {};
template <
    typename Derived,
    typename... Inputs,
    typename StateT,
    typename CommandT,
    typename OutputT>
class Actuator<
    Derived,
    attachment::SimInputs<Inputs...>,
    StateT,
    CommandT,
    OutputT> : public attachment::Attachment {
 public:
  using DerivedType = Derived;
  using ActuatorBase = Actuator;
  using InputList = util::TypeList<Inputs...>;
  using State = StateT;
  using Command = CommandT;
  using Output = OutputT;
  // The key an .arow declares one under.
  static constexpr std::string_view kKey = "actuator";

  // An actuator pushing along `axis`.
  //
  // options: its period.
  // axis: what it pushes along, in its joint's frame; any nonzero length until
  //   NormalizeAxis.
  // Example: Actuator(options, Vector3<float>::UnitZ())
  Actuator() = default;
  Actuator(
      attachment::AttachmentOptions options, const math::Vector3<float>& axis
  )
      : Attachment(options), axis_(axis) {}

  // The direction it pushes along, in its joint's frame: unit once configured.
  const math::Vector3<float>& Axis() const { return axis_; }
  // Scales its axis to unit length, once it's been checked.
  //
  // Requires: a nonzero axis (WhyInvalidAxis).
  // Example: kind.NormalizeAxis();
  void NormalizeAxis() { axis_ = axis_.Normalize(); }

  // What's wrong with its axis for a joint: zero, or along no direction the
  // joint can move -- an actuator that would silently do nothing. An axis only
  // partly along the joint's freedom is fine: only that component does work. It
  // comes from the .arow, so interface throws on it.
  //
  // Subspace: the joint's S type.
  // subspace: the joint's motion subspace.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = kind.WhyInvalidAxis(s)) { throw ...; }
  template <typename Subspace>
  std::optional<std::string> WhyInvalidAxis(const Subspace& subspace) const {
    if (axis_.Norm() <= kNegligibleWeight) {
      return "the axis must be nonzero.";
    }
    const auto weights = spatial::AxisWeights(
        subspace, axis_.Normalize(), FirstSpatialRow(Derived::kEffort)
    );
    for (const float weight : weights) {
      if (std::abs(weight) > kNegligibleWeight) {
        return std::nullopt;
      }
    }
    return "the joint has no degree of freedom along the requested axis.";
  }

  // One tick: drives when an update is due, else carries `last` forward.
  //
  // clock: the sim's clock at the tick's start.
  // dt: the tick's length, in s.
  // inputs: its inputs, at its joint.
  // last: what it last published.
  // command: (out) its command; a used-up kind clears it.
  // state: (out) what it keeps between updates.
  // out: (out) what it publishes this tick.
  // Example: kind.Update(clock, dt, qd, s, last, &command, &state, &out);
  void Update(
      const clock::SimClock& clock,
      float dt,
      const typename Inputs::Value&... inputs,
      const attachment::Reading<OutputT>& last,
      CommandT* command,
      StateT* state,
      attachment::Reading<OutputT>* out
  ) const {
    UpdateIfDue(clock, dt, last, out, [&](const auto& tick, OutputT* value) {
      static_cast<const Derived&>(*this).Drive(
          tick, inputs..., command, state, value
      );
    });
  }

  // Adds `effort` along its axis to a joint's generalized forces: S^T (effort
  // e), one term per coordinate with a non-negligible weight.
  //
  // Subspace: the joint's S type.
  // Force: the generalized force type.
  // subspace: the joint's motion subspace.
  // effort: N for a force, N*m for a torque.
  // torque: (out) the joint's generalized forces, added to.
  // Example: kind.AddEffort(s, out.effort, &tau);
  template <typename Subspace, typename Force>
  void AddEffort(const Subspace& subspace, float effort, Force* torque) const {
    auto weights = spatial::AxisWeights(
        subspace, axis_, FirstSpatialRow(Derived::kEffort)
    );
    for (float& weight : weights) {
      weight = std::abs(weight) > kNegligibleWeight ? weight * effort : 0.0F;
    }
    *torque += Force(
        weights[0], weights[1], weights[2], weights[3], weights[4], weights[5]
    );
  }

  // The joint's rate along its axis, from its generalized velocity through S.
  //
  // Subspace: the joint's S type.
  // Velocity: the generalized velocity type.
  // subspace: the joint's motion subspace.
  // qd: its generalized velocity.
  // Returns: rad/s for a torque, m/s for a force.
  // Example: const float rotor_rate = Rate(subspace, qd) / gear_ratio;
  template <typename Subspace, typename Velocity>
  float Rate(const Subspace& subspace, const Velocity& qd) const {
    const auto rates = subspace * qd;
    if constexpr (Derived::kEffort == EffortKind::kAngular) {
      return rates.Angular().Dot(axis_);
    } else {
      return rates.Linear().Dot(axis_);
    }
  }

 private:
  math::Vector3<float> axis_ = math::Vector3<float>::UnitX();  // e
};

}  // namespace achilles::domain::actuation
