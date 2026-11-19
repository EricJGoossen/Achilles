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

// Which field each kind's input reads: another algorithm's shared field, or
// one of this algorithm's own.
// The field each own input is.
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

// Input's own field: AttachmentInputs' entries follow kFirstInput (scene inputs
// included -- the index, not the field, says where it's read), and an own
// input is the field kOwnFieldOf names.
template <typename Input>
inline constexpr AttachmentField kInputFieldOf = static_cast<
    AttachmentField>(static_cast<std::size_t>(AttachmentField::kFirstInput) + util::kIndexOfV<Input, attachment_kinds::AttachmentInputs>);
template <typename Quantity>
inline constexpr AttachmentField
    kInputFieldOf<attachment_kinds::OwnInput<Quantity>> = kOwnFieldOf<Quantity>;

// An own input's field gives its quantity's Value.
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

template <typename S, typename Inputs>
struct ReadOpImpl;

template <typename S, typename... Inputs>
struct ReadOpImpl<S, util::TypeList<Inputs...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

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
  ScalarOperationT dt_;
};

template <typename S, typename Inputs, typename Scene>
struct ObserveOpImpl;

template <typename S, typename... Inputs, typename... SceneIns>
struct ObserveOpImpl<
    S,
    util::TypeList<Inputs...>,
    util::TypeList<SceneIns...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;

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
  ScalarOperationT dt_;
};

template <typename S, typename Inputs>
struct DriveOpImpl;

template <typename S, typename... Inputs>
struct DriveOpImpl<S, util::TypeList<Inputs...>> {
  using FieldEnum = AttachmentField;
  using ArgData = engine::spec::ArgData<FieldEnum>;
  using ArgIndex = engine::spec::ArgIndex;
  using Subspace =
      attachment_kinds::InputValueT<attachment_kinds::SubspaceInput>;
  using Torque = attachment_kinds::InputValueT<attachment_kinds::TorqueTarget>;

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
  ScalarOperationT dt_;
};

template <typename S, typename Inputs>
struct InitOpImpl;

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

// One (instance, body) pair of a scanning kind: on a tick it samples, hands
// the instance its own inputs (at its mount joint) and that body's scene
// values to accumulate into its state. Run over the kind's segment against
// every body (policy::traversal::LinkedSegmentScanTraversal).
template <domain::attachment::SensorHasScene S>
using ObserveOp = detail::ObserveOpImpl<
    S,
    attachment_kinds::KindInputs<S>,
    attachment_kinds::KindScene<S>>;

// Runs one kind's sensor on its inputs, read in place at its mount row,
// when a sample is due, into kOutput -- or carries the last published
// reading forward when it isn't.
// Run over that kind's segment of the sensing rows only.
template <domain::attachment::SensorLike S>
using ReadOp = detail::ReadOpImpl<S, attachment_kinds::KindInputs<S>>;

// Runs one actuator kind's instances, the mirror of ReadOp: each works out its
// effort from its command and its inputs, read in place at its joint, when an
// update is due -- or carries its last one forward when it isn't -- and adds it
// to the torque the coming tick reads. Actuators on one joint add: a list's
// rows run one at a time.
template <domain::attachment::ActuatorLike S>
using DriveOp = detail::DriveOpImpl<S, attachment_kinds::KindInputs<S>>;

// Starts one kind's instances, sensor or actuator: clears their commands, seeds
// their state from their configuration, and fills their first output, if their
// kind has one. An output's sequence stays 0, so the first tick updates. Reads
// the kind's inputs at its mount row, like ReadOp.
template <domain::attachment::AttachmentLike S>
using InitOp = detail::InitOpImpl<S, attachment_kinds::KindInputs<S>>;

// Each op template checked against one real kind of its shape.
static_assert(engine::spec::OpLike<ReadOp<domain::sensing::Encoder>>);
static_assert(engine::spec::OpLike<ObserveOp<domain::sensing::Lidar>>);
static_assert(engine::spec::OpLike<DriveOp<domain::actuation::DcMotor>>);
static_assert(engine::spec::OpLike<InitOp<domain::sensing::Encoder>>);

}  // namespace achilles::algorithms::attachment
