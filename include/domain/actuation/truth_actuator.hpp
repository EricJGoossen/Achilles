// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Exact force and torque actuators.

#pragma once

#include <string_view>
#include <tuple>

#include "domain/actuation/actuator.hpp"

namespace achilles::domain::actuation {

// A one-tick effort: what Apply() adds to, and the tick uses up.
// Example: sim.Actuator<truth::Torque>("yaw").Apply(2.0F);
struct EffortCommand {
  float effort = 0.0F;  // N or N*m, summed until the tick
};

// The effort the joint got.
// Example: float applied = handle.Read().value.effort;
struct EffortOutput {
  float effort = 0.0F;  // N or N*m
};

// An ideal actuator: puts its command on the joint exactly, with no error --
// the mirror of a truth sensor, for a controller that's allowed to cheat or
// for checking a real actuator model against. The effort commanded since the
// last tick is that tick's alone.
// Example: sim.Actuator<truth::Force>("slide").Apply(4.0F);
template <EffortKind E>
class TruthActuator : public Actuator<
                          TruthActuator<E>,
                          SimInputs<>,
                          NoState,
                          EffortCommand,
                          EffortOutput> {
  using Base = Actuator<
      TruthActuator<E>,
      SimInputs<>,
      NoState,
      EffortCommand,
      EffortOutput>;

 public:
  static constexpr EffortKind kEffort = E;  // what it pushes
  static constexpr std::string_view kListName =
      E == EffortKind::kAngular ? "angular" : "linear";

  TruthActuator() = default;
  // Nothing to set beyond what every actuator has: period, and axis.
  // Example: TruthActuator<E>::Params{}
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  // A truth actuator along `axis`.
  //
  // options: its period.
  // axis: what it pushes along, in its joint's frame.
  // Example: truth::Torque yaw(AttachmentOptions{}, Vector3<float>::UnitZ());
  TruthActuator(
      AttachmentOptions options, const domain::math::Vector3<float>& axis
  )
      : Base(options, axis) {}
  // The same, from its (empty) settings, as every kind is built.
  //
  // options: its period.
  // axis: what it pushes along, in its joint's frame.
  // Example: truth::Torque yaw(options, axis, {});
  TruthActuator(
      AttachmentOptions options,
      const domain::math::Vector3<float>& axis,
      const Params& /*params*/
  )
      : Base(options, axis) {}

  // One update: the effort commanded since the last tick, exactly, used up.
  //
  // command: (out) the effort, cleared.
  // out: (out) the effort the joint gets.
  // Example: actuator.Drive(tick, &command, nullptr, &out);
  void Drive(
      const AttachmentTick& /*tick*/,
      EffortCommand* command,
      NoState* /*state*/,
      EffortOutput* out
  ) const {
    out->effort = command->effort;
    command->effort = 0.0F;
  }
};

// The truth actuators, by what they push with.
namespace truth {

// An exact torque about its axis, N*m.
using Torque = TruthActuator<EffortKind::kAngular>;
// An exact force along its axis, N.
using Force = TruthActuator<EffortKind::kLinear>;

}  // namespace truth

}  // namespace achilles::domain::actuation
