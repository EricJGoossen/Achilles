// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The attachment algorithm: its ops.

#pragma once

#include <array>
#include <cstddef>
#include <memory>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/clock/sim_clock.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::attachment {

// The field of this Algorithm's own that an own input of Quantity reads
// (the specializations below); kCount for any other quantity.
template <typename Quantity>
inline constexpr AttachmentField kOwnFieldOf = AttachmentField::kCount;
template <>
inline constexpr AttachmentField
    kOwnFieldOf<domain::attachment::quantity::VisualPose> =
        AttachmentField::kVisualPose;
template <>
inline constexpr AttachmentField
    kOwnFieldOf<domain::attachment::quantity::VisualExtents> =
        AttachmentField::kVisualExtents;
template <>
inline constexpr AttachmentField
    kOwnFieldOf<domain::attachment::quantity::VisualColor> =
        AttachmentField::kVisualColor;
template <>
inline constexpr AttachmentField
    kOwnFieldOf<domain::attachment::quantity::VisualShape> =
        AttachmentField::kVisualShape;

// The field an input reads: AttachmentInputs' entries follow kFirstInput, scene
// inputs included (the index, not the field, says where it's read), and an own
// input is the field kOwnFieldOf names.
template <typename Input>
inline constexpr AttachmentField kInputFieldOf = static_cast<
    AttachmentField>(static_cast<std::size_t>(AttachmentField::kFirstInput) + util::kIndexOfV<Input, attachment_kinds::AttachmentInputs>);
template <typename Quantity>
inline constexpr AttachmentField
    kInputFieldOf<attachment_kinds::OwnInput<Quantity>> = kOwnFieldOf<Quantity>;

// Whether an own input's field assembles to its quantity's Value.
template <typename Quantity>
inline constexpr bool kOwnFieldGivesValue = std::is_same_v<
    typename Quantity::Value,
    engine::assembly::AssembledT<
        typename AttachmentFieldTraits<kOwnFieldOf<Quantity>>::Assembler>>;
static_assert(kOwnFieldGivesValue<domain::attachment::quantity::VisualPose>);
static_assert(kOwnFieldGivesValue<domain::attachment::quantity::VisualExtents>);
static_assert(kOwnFieldGivesValue<domain::attachment::quantity::VisualColor>);
static_assert(kOwnFieldGivesValue<domain::attachment::quantity::VisualShape>);

namespace detail {

// ReadOp, with the kind's inputs unpacked (the specialization below).
// Example: detail::ReadOpImpl<Encoder, KindInputs<Encoder>>
template <typename S, typename Inputs>
struct ReadOpImpl;

// ReadOp for one sensor kind S over its Inputs.
// Example: ReadOp<Encoder> op(dt);
template <typename S, typename... Inputs>
struct ReadOpImpl<S, util::TypeList<Inputs...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: ReadOp<Encoder> op(0.002F);
  explicit ReadOpImpl(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, sizeof...(Inputs) + 3> kInputs = {
      ArgData{AttachmentField::kConfig, ArgIndex::kTarget},
      ArgData{kInputFieldOf<attachment_kinds::ClockInput>, ArgIndex::kLink},
      ArgData{kInputFieldOf<Inputs>, ArgIndex::kLink}...,
      ArgData{AttachmentField::kPublished, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 2> kOutputs = {
      ArgData{AttachmentField::kState, ArgIndex::kTarget},
      ArgData{AttachmentField::kOutput, ArgIndex::kTarget},
  };

  // Updates the sensor's state and output from its inputs.
  // Example: op(sensor, clock, inputs..., last, &state, &out);
  void operator()(
      const S& sensor,
      const domain::clock::SimClock& clock,
      const attachment_kinds::InputValueT<Inputs>&... inputs,
      const attachment_kinds::KindOutput<S>& last,
      attachment_kinds::KindState<S>* state,
      attachment_kinds::KindOutput<S>* out
  ) const {
    sensor.Update(
        clock, dt_, inputs..., last.value, &state->value, &out->value
    );
  }

 private:
  ScalarOperationT dt_;  // the tick, in s
};

// ObserveOp, with the kind's inputs and scene unpacked (the specialization
// below).
// Example: detail::ObserveOpImpl<Lidar, KindInputs<Lidar>, KindScene<Lidar>>
template <typename S, typename Inputs, typename Scene>
struct ObserveOpImpl;

// ObserveOp for one scanning kind S over its Inputs and scene inputs.
// Example: ObserveOp<Lidar> op(dt);
template <typename S, typename... Inputs, typename... SceneIns>
struct ObserveOpImpl<
    S,
    util::TypeList<Inputs...>,
    util::TypeList<SceneIns...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: ObserveOp<Lidar> op(0.002F);
  explicit ObserveOpImpl(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<
      ArgData,
      sizeof...(Inputs) + sizeof...(SceneIns) + 3>
      kInputs = {
          ArgData{AttachmentField::kConfig, ArgIndex::kTarget},
          ArgData{kInputFieldOf<attachment_kinds::ClockInput>, ArgIndex::kLink},
          ArgData{kInputFieldOf<Inputs>, ArgIndex::kLink}...,
          ArgData{kInputFieldOf<SceneIns>, ArgIndex::kScene}...,
          ArgData{AttachmentField::kPublished, ArgIndex::kTarget},
      };
  static constexpr std::array<ArgData, 1> kOutputs = {
      ArgData{AttachmentField::kState, ArgIndex::kTarget},
  };

  // Scans one body into the sensor's state.
  // Example: op(sensor, clock, inputs..., scene..., last, &state);
  void operator()(
      const S& sensor,
      const domain::clock::SimClock& clock,
      const attachment_kinds::InputValueT<Inputs>&... inputs,
      const attachment_kinds::InputValueT<SceneIns>&... scene,
      const attachment_kinds::KindOutput<S>& last,
      attachment_kinds::KindState<S>* state
  ) const {
    sensor.Scan(clock, dt_, last.value, &state->value, inputs..., scene...);
  }

 private:
  ScalarOperationT dt_;  // the tick, in s
};

// DriveOp, with the kind's inputs unpacked (the specialization below).
// Example: detail::DriveOpImpl<DcMotor, KindInputs<DcMotor>>
template <typename S, typename Inputs>
struct DriveOpImpl;

// DriveOp for one actuator kind S over its Inputs.
// Example: DriveOp<DcMotor> op(dt);
template <typename S, typename... Inputs>
struct DriveOpImpl<S, util::TypeList<Inputs...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;
  using Subspace =
      attachment_kinds::InputValueT<attachment_kinds::SubspaceInput>;
  using Torque = attachment_kinds::InputValueT<attachment_kinds::TorqueTarget>;

  // An op for a tick of `dt`.
  //
  // dt: the tick's length, in s.
  // Example: DriveOp<DcMotor> op(0.002F);
  explicit DriveOpImpl(ScalarOperationT dt) : dt_(dt) {}

  static constexpr std::array<ArgData, sizeof...(Inputs) + 4> kInputs = {
      ArgData{AttachmentField::kConfig, ArgIndex::kTarget},
      ArgData{kInputFieldOf<attachment_kinds::ClockInput>, ArgIndex::kLink},
      ArgData{kInputFieldOf<attachment_kinds::SubspaceInput>, ArgIndex::kLink},
      ArgData{kInputFieldOf<Inputs>, ArgIndex::kLink}...,
      ArgData{AttachmentField::kPublished, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData, 4> kOutputs = {
      ArgData{AttachmentField::kCommand, ArgIndex::kTarget},
      ArgData{AttachmentField::kState, ArgIndex::kTarget},
      ArgData{AttachmentField::kOutput, ArgIndex::kTarget},
      ArgData{kInputFieldOf<attachment_kinds::TorqueTarget>, ArgIndex::kLink},
  };

  // Updates the actuator and adds its effort onto the joint's torque.
  // Example: op(motor, clock, S, inputs..., last, &cmd, &state, &out, &tau);
  void operator()(
      const S& actuator,
      const domain::clock::SimClock& clock,
      const Subspace& subspace,
      const attachment_kinds::InputValueT<Inputs>&... inputs,
      const attachment_kinds::KindOutput<S>& last,
      attachment_kinds::KindCommand<S>* command,
      attachment_kinds::KindState<S>* state,
      attachment_kinds::KindOutput<S>* out,
      Torque* torque
  ) const {
    actuator.Update(
        clock,
        dt_,
        inputs...,
        last.value,
        &command->value,
        &state->value,
        &out->value
    );
    actuator.AddEffort(subspace, out->value.value.effort, torque);
  }

 private:
  ScalarOperationT dt_;  // the tick, in s
};

// InitOp, with the kind's inputs unpacked (the specialization below).
// Example: detail::InitOpImpl<Encoder, KindInputs<Encoder>>
template <typename S, typename Inputs>
struct InitOpImpl;

// InitOp for one kind S over its Inputs.
// Example: InitOp<Encoder> op;
template <typename S, typename... Inputs>
struct InitOpImpl<S, util::TypeList<Inputs...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

  static constexpr std::array<ArgData, sizeof...(Inputs) + 1> kInputs = {
      ArgData{AttachmentField::kConfig, ArgIndex::kTarget},
      ArgData{kInputFieldOf<Inputs>, ArgIndex::kLink}...,
  };
  static constexpr std::array<ArgData, 3> kOutputs = {
      ArgData{AttachmentField::kCommand, ArgIndex::kTarget},
      ArgData{AttachmentField::kState, ArgIndex::kTarget},
      ArgData{AttachmentField::kOutput, ArgIndex::kTarget},
  };

  // Clears the command and fills the first state and output.
  // Example: op(attachment, inputs..., &command, &state, &out);
  void operator()(
      const S& attachment,
      const attachment_kinds::InputValueT<Inputs>&... inputs,
      attachment_kinds::KindCommand<S>* command,
      attachment_kinds::KindState<S>* state,
      attachment_kinds::KindOutput<S>* out
  ) const {
    *command = attachment_kinds::KindCommand<S>{};
    // Value-initialized in place: a kind's state can be megabytes (a
    // camera's images), too big for the temporary an assignment makes.
    std::construct_at(state);
    *out = attachment_kinds::KindOutput<S>{};
    domain::attachment::Attachment::InitializeState(attachment, &state->value);
    domain::attachment::Attachment::InitializeOutput(
        attachment, &out->value.value, inputs...
    );
  }
};

}  // namespace detail

// One (instance, body) pair of a scanning kind: on a sampling tick, hands the
// instance its own inputs at its mount and that body's scene values to fold
// into its state. Run over the kind's segment against every body
// (LinkedSegmentScanTraversal).
template <domain::attachment::SensorHasScene S>
using ObserveOp = detail::ObserveOpImpl<
    S,
    attachment_kinds::KindInputs<S>,
    attachment_kinds::KindScene<S>>;

// Runs one sensor kind on its inputs, read in place at its mount, into
// kOutput when a sample is due, or carries the last reading forward. Run over
// that kind's segment only.
template <domain::attachment::SensorLike S>
using ReadOp = detail::ReadOpImpl<S, attachment_kinds::KindInputs<S>>;

// ReadOp's mirror for one actuator kind: works out each effort from its
// command and inputs when due, or carries the last forward, and adds it onto
// the torque the coming tick reads. Actuators on one joint add, since a list's
// rows run one at a time.
template <domain::attachment::ActuatorLike S>
using DriveOp = detail::DriveOpImpl<S, attachment_kinds::KindInputs<S>>;

// Starts one kind's instances: clears their commands, seeds their state from
// their configuration, and fills their first output if the kind has one. The
// output's sequence stays 0, so the first tick updates.
template <domain::attachment::AttachmentLike S>
using InitOp = detail::InitOpImpl<S, attachment_kinds::KindInputs<S>>;

// Each op template checked against one real kind of its shape.
static_assert(engine::spec::OpLike<ReadOp<domain::sensing::Encoder>>);
static_assert(engine::spec::OpLike<ObserveOp<domain::sensing::Lidar>>);
static_assert(engine::spec::OpLike<DriveOp<domain::actuation::DcMotor>>);
static_assert(engine::spec::OpLike<InitOp<domain::sensing::Encoder>>);

}  // namespace achilles::algorithms::attachment
