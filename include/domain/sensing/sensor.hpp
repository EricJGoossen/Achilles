// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every sensor kind is written in.
// Doc: docs/code/domain_sensing_sensor.md

#pragma once

#include <cstddef>
#include <string_view>

#include "domain/attachment/attachment.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/clock/sim_clock.hpp"
#include "util/tmp.hpp"

namespace achilles::domain::sensing {

// What a kind is written in, from the attachment layer.
using attachment::AttachmentOptions;
using attachment::AttachmentTick;
using attachment::NoState;
using attachment::SceneInputs;
using attachment::SimInputs;
namespace quantity = attachment::quantity;

// The base every sensor kind derives from (CRTP), mirroring Actuator. Inputs
// are the SimInputs it reads at its mount joint; StateT what it keeps between
// samples (NoState if nothing); OutputT one sample. The derived class is the
// instance's configuration, stored whole in sim memory, so it's trivially
// copyable. Read runs only when a sample is due; a scanning kind's Observe
// runs once per body first. It never names an algorithm: the engine binds
// each quantity (attachment_bindings.hpp). No virtuals.
// Example:
//   static constexpr std::string_view kListName = "...";
//   struct Params { ... };
//   static constexpr auto kSettings = std::tuple{...};
//   static std::optional<std::string> WhyInvalid(const Params&);  // optional
//   void Read(const AttachmentTick&, const Input&..., StateT*, OutputT*) const;
//   void Initialize(const AttachmentTick&, StateT*) const;        // optional
//   void InitializeOutput(const AttachmentTick&, const Input&...,
//                         OutputT*) const;                        // optional
//   using Scene = SceneInputs<...>;                                // scanning
//   void Observe(const AttachmentTick&, const Input&...,
//                const SceneInput&..., StateT*) const;            // scanning
template <typename Derived, typename Inputs, typename StateT, typename OutputT>
class Sensor;

// The Sensor base for a kind reading Inputs... (see the declaration above).
// Example: class Gyroscope : public Sensor<Gyroscope, SimInputs<...>, ...> {};
template <
    typename Derived,
    typename... Inputs,
    typename StateT,
    typename OutputT>
class Sensor<Derived, attachment::SimInputs<Inputs...>, StateT, OutputT>
    : public attachment::Attachment {
 public:
  using DerivedType = Derived;
  using SensorBase = Sensor;
  using InputList = util::TypeList<Inputs...>;
  static constexpr std::size_t kInputCount = sizeof...(Inputs);
  using State = StateT;
  using Command = attachment::NoCommand;
  using Output = OutputT;
  // The key an .arow declares one under.
  static constexpr std::string_view kKey = "sensor";

  using Attachment::Attachment;

  // One tick: reads when a sample is due, else carries `last` forward.
  //
  // clock: the sim's clock at the tick's start.
  // dt: the tick's length, in s.
  // inputs: its inputs, at its mount row.
  // last: what it last published.
  // state: (out) what it keeps between samples.
  // out: (out) what it publishes this tick.
  // Example: kind.Update(clock, dt, qd, last, &state, &out);
  void Update(
      const clock::SimClock& clock,
      float dt,
      const typename Inputs::Value&... inputs,
      const attachment::Reading<OutputT>& last,
      StateT* state,
      attachment::Reading<OutputT>* out
  ) const {
    UpdateIfDue(clock, dt, last, out, [&](const auto& tick, OutputT* value) {
      static_cast<const Derived&>(*this).Read(tick, inputs..., state, value);
    });
  }

  // One body of a scanning kind's tick: hands Observe its own inputs and that
  // body's scene values when a sample is due, by the same Due as Update, so the
  // two agree.
  //
  // Values: its inputs' values, then the scene's.
  // clock: the sim's clock at the tick's start.
  // dt: the tick's length, in s.
  // last: what it last published.
  // state: (out) what Observe accumulates into.
  // values: its own inputs, then the body's scene values.
  // Example: kind.Scan(clock, dt, last, &state, pose, body_pose, extents);
  template <typename... Values>
  void Scan(
      const clock::SimClock& clock,
      float dt,
      const attachment::Reading<OutputT>& last,
      StateT* state,
      const Values&... values
  ) const {
    if (Due(clock.time, dt, last)) {
      static_cast<const Derived&>(*this).Observe(
          TickAt(clock, dt), values..., state
      );
    }
  }
};

}  // namespace achilles::domain::sensing
