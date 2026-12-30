// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What sensors and actuators share: options, readings, ticks, what an
// actuator pushes, and the Attachment base.

#pragma once

#include <cstddef>
#include <cstdint>

#include "domain/attachment/attachment_contract.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/spatial/dual.hpp"
#include "util/tmp.hpp"

// What sensors and actuators have in common: each is an attachment, mounted on
// a joint, declared in the .arow, and run by the sim at its own rate with its
// own random stream.
namespace achilles::domain::attachment {

// The sim quantities a kind reads at its mount joint (sim_quantities.hpp).
// Example: Sensor<Gyroscope, SimInputs<quantity::SpatialVelocity>, ...>
template <typename... Inputs>
struct SimInputs {};

// The sim quantities a scanning kind reads at every body.
// Example: using Scene = SceneInputs<quantity::CollisionPose>;
template <typename... Inputs>
struct SceneInputs {
  using List = util::TypeList<Inputs...>;
};

// The State of a kind that keeps none.
// Example: Sensor<TruthSensor<Q>, SimInputs<Q>, NoState, Value>
struct NoState {};

// The Command of a kind nobody commands: every sensor.
// Example: using Command = NoCommand;
struct NoCommand {};

// Per-instance settings every attachment has, whatever it models.
// Example: AttachmentOptions{.period = 0.01F}
struct AttachmentOptions {
  // s between updates; 0 updates every tick. An attachment whose period
  // hasn't elapsed holds what it last did: a sensor reports its last reading
  // again, an actuator keeps applying its last effort.
  float period = 0.0F;
};

// What an attachment last did: its output, when, and how many updates it has
// made -- 0 until its first.
// Example: Reading<float> last = handle.Read();
template <typename OutputT>
struct Reading {
  OutputT value{};             // its output
  double sample_time = 0.0;    // when, in s since Init
  std::uint32_t sequence = 0;  // updates made; 0 before the first
};

// Everything about "now" an attachment receives. stream and tick key a
// counter-based generator (domain::random::CounterRng), so a draw depends only
// on (stream, tick, draw index), reproducibly whichever thread runs which
// instance.
// Example: random::CounterRng rng(tick.stream, tick.tick);
struct AttachmentTick {
  float dt = 0.0F;           // the tick's length, s
  double time = 0.0;         // the tick's start, s since Init
  std::uint64_t tick = 0;    // ticks since Init
  std::uint64_t stream = 0;  // the instance's random stream
};

// What an actuator pushes along its axis: a force (linear) or a torque
// (angular).
enum class EffortKind : std::uint8_t {
  kLinear,   // a force, N
  kAngular,  // a torque, N m
};

// Which half of a motion subspace an effort kind acts in (spatial/dual.hpp).
//
// kind: the effort kind.
// Returns: spatial::kAngularRows or spatial::kLinearRows.
// Example: auto weights = AxisWeights(s, axis, FirstSpatialRow(kEffort));
constexpr std::size_t FirstSpatialRow(EffortKind kind) {
  return kind == EffortKind::kAngular ? spatial::kAngularRows
                                      : spatial::kLinearRows;
}

// The base of Sensor and Actuator: an instance's options and random stream,
// and when it updates. Kinds derive from Sensor or Actuator, never this.
// Example: class Encoder : public Sensor<Encoder, ...> { ... };
class Attachment {
 public:
  Attachment() = default;
  // An attachment with `options`.
  //
  // options: its period.
  // Example: Attachment base(AttachmentOptions{.period = 0.01F});
  explicit Attachment(AttachmentOptions options) : options_(options) {}

  const AttachmentOptions& Options() const { return options_; }

  // This instance's random stream (AttachmentTick::stream), set when it's
  // placed in the sim from the seed and its index, so no two instances draw
  // alike.
  std::uint64_t Stream() const { return stream_; }
  void SetStream(std::uint64_t stream) { stream_ = stream; }

  // Whether an update is due: always for the first, then once `period` has
  // elapsed -- within half a tick, so a whole number of ticks isn't missed to
  // rounding.
  //
  // OutputT: its kind's output.
  // time: the sim time, in s.
  // dt: the tick's length, in s.
  // last: what it last published.
  // Returns: whether to update.
  // Example: if (Due(clock.time, dt, last)) { ... }
  template <typename OutputT>
  bool Due(double time, float dt, const Reading<OutputT>& last) const {
    return last.sequence == 0 ||
           time - last.sample_time >= options_.period - (0.5F * dt);
  }

  // What it's handed for a tick.
  //
  // clock: the sim's clock at the tick's start.
  // dt: the tick's length, in s.
  // Returns: the tick, with this instance's stream.
  // Example: Read(TickAt(clock, dt), inputs..., state, &out);
  AttachmentTick TickAt(const clock::SimClock& clock, float dt) const {
    return {dt, clock.time, clock.tick, stream_};
  }

  // One tick of an instance: when an update is due, `update` makes a new
  // output, stamped with the time and the next sequence number; otherwise
  // `last` carries forward.
  //
  // OutputT: its kind's output.
  // UpdateFn: callable as update(tick, OutputT*).
  // clock: the sim's clock at the tick's start.
  // dt: the tick's length, in s.
  // last: what it last published.
  // out: (out) what it publishes this tick.
  // update: makes a new output.
  // Example: UpdateIfDue(clock, dt, last, out, [&](auto& tick, auto* v) {});
  template <typename OutputT, typename UpdateFn>
  void UpdateIfDue(
      const clock::SimClock& clock,
      float dt,
      const Reading<OutputT>& last,
      Reading<OutputT>* out,
      const UpdateFn& update
  ) const {
    if (!Due(clock.time, dt, last)) {
      *out = last;
      return;
    }
    Reading<OutputT> reading;
    update(TickAt(clock, dt), &reading.value);
    reading.sample_time = clock.time;
    reading.sequence = last.sequence + 1;
    *out = reading;
  }

  // Seeds an instance's state from its configuration: its kind's Initialize if
  // it declares one, else value-initialized.
  //
  // S: the kind.
  // kind: the instance's configuration.
  // state: (out) its state.
  // Example: Attachment::InitializeState(config, &state->value);
  template <AttachmentLike S>
  static void InitializeState(const S& kind, typename S::State* state) {
    if constexpr (AttachmentHasInit<S>) {
      kind.Initialize(AttachmentTick{0.0F, 0.0, 0, kind.Stream()}, state);
    }
  }

  // Fills an instance's first output from its inputs, if its kind has
  // InitializeOutput.
  //
  // S: the kind.
  // Values: its inputs' values.
  // kind: the instance's configuration.
  // out: (out) its first output.
  // inputs: its inputs, at its mount row.
  // Example: Attachment::InitializeOutput(config, &out->value, inputs...);
  template <AttachmentLike S, typename... Values>
  static void InitializeOutput(
      const S& kind, typename S::Output* out, const Values&... inputs
  ) {
    if constexpr (AttachmentHasOutputInit<S>) {
      kind.InitializeOutput(
          AttachmentTick{0.0F, 0.0, 0, kind.Stream()}, inputs..., out
      );
    }
  }

 private:
  AttachmentOptions options_;  // its period
  std::uint64_t stream_ = 0;   // its random stream
};

}  // namespace achilles::domain::attachment
