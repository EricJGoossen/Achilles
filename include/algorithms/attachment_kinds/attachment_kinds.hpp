// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The registered sensor and actuator kinds.
// Doc: docs/code/algorithms_attachment_kinds_attachment_kinds.md

#pragma once

#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/attachment_kinds/attachment_bindings.hpp"
#include "algorithms/clock/clock_data.hpp"
#include "domain/actuation/dc_motor.hpp"
#include "domain/actuation/truth_actuator.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/attachment/attachment_contract.hpp"
#include "domain/sensing/accelerometer.hpp"
#include "domain/sensing/attitude.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "domain/sensing/lidar.hpp"
#include "domain/sensing/limit_switch.hpp"
#include "domain/sensing/magnetometer.hpp"
#include "domain/sensing/truth_sensor.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

// The kinds the sim hosts, and how each is stored and bound to the sim: what
// the attachment algorithm is built from.
namespace achilles::algorithms::attachment_kinds {

using domain::attachment::ActuatorLike;
using domain::attachment::AttachmentLike;
using domain::attachment::AttachmentTick;
using domain::attachment::Reading;
using domain::attachment::SensorHasScene;
using domain::attachment::SensorLike;

// One of kind S's records as the attachments' segmented fields store it
// (attachment_data.hpp): R tagged with its kind, so two kinds sharing a record
// type (two keeping NoState) still name different segments. Same size and
// bytes as R.
// Example: KindRecord<Encoder, Encoder::State> state;
template <typename S, typename R>
struct KindRecord {
  R value{};  // the record
};

// Kind S's stored State.
template <typename S>
using KindState = KindRecord<S, typename S::State>;
// Kind S's stored Command.
template <typename S>
using KindCommand = KindRecord<S, typename S::Command>;
// Kind S's stored Output, as a Reading.
template <typename S>
using KindOutput = KindRecord<S, Reading<typename S::Output>>;
// The bound inputs kind S reads at its mount.
template <typename S>
using KindInputs = util::TransformT<BoundInputT, typename S::InputList>;

// A kind's scene inputs: none unless it scans (the specialization below).
// Example: typename KindSceneOf<Encoder>::Type  // TypeList<>
template <typename S>
struct KindSceneOf {
  using Type = util::TypeList<>;
};
// A scanning kind's scene inputs, bound.
template <SensorHasScene S>
struct KindSceneOf<S> {
  using Type = util::TransformT<BoundInputT, typename S::Scene::List>;
};
// The bound scene inputs kind S reads at every body.
template <typename S>
using KindScene = typename KindSceneOf<S>::Type;

// Whether an input can be read in place at a joint: shared and ordered by
// joint, as an own input always is.
template <typename Input>
inline constexpr bool kInputOnJoints =
    InputSource<Input>::kShared && std::is_same_v<
                                       typename InputSource<Input>::Ordering,
                                       policy::ordering::TopologicalOrdering>;
template <typename Quantity>
inline constexpr bool kInputOnJoints<OwnInput<Quantity>> = true;

// Whether every input of a list can.
template <typename List>
inline constexpr bool kOnJoints = false;
template <typename... Inputs>
inline constexpr bool kOnJoints<util::TypeList<Inputs...>> =
    (kInputOnJoints<Inputs> && ...);

// A list of inputs less the own ones: those reading another Algorithm's field
// (the specialization below).
// Example: ForeignInputsT<KindInputs<Camera>>
template <typename List>
struct ForeignInputs;
// The foreign inputs of one TypeList.
template <typename... Inputs>
struct ForeignInputs<util::TypeList<Inputs...>> {
  using Type = util::ConcatT<
      util::TypeList<>,
      std::conditional_t<
          kIsOwnInput<Inputs>,
          util::TypeList<>,
          util::TypeList<Inputs>>...>;
};
// The foreign inputs of a list (ForeignInputs).
template <typename List>
using ForeignInputsT = typename ForeignInputs<List>::Type;

// SensorHasScene as a trait, for SegmentOps' filter.
// Example: SegmentOps<ObserveOp, AttachmentKinds, Traversal, ScansScene>(dt)
template <typename S>
struct ScansScene : std::bool_constant<SensorHasScene<S>> {};
// SensorLike as a trait, for SegmentOps' filter.
// Example: SegmentOps<ReadOp, AttachmentKinds, Traversal, IsSensor>(dt)
template <typename S>
struct IsSensor : std::bool_constant<SensorLike<S>> {};
// ActuatorLike as a trait, for SegmentOps' filter.
// Example: SegmentOps<DriveOp, AttachmentKinds, Traversal, IsActuator>(dt)
template <typename S>
struct IsActuator : std::bool_constant<ActuatorLike<S>> {};

// Every sensor kind the sim hosts, listed once: the modelled sensors, then the
// truth sensors. A kind is a type; what varies between its instances (mount,
// error model, rate) is data in the .arow under its kListName. A kind with no
// instances costs one empty loop per pass.
using SensorKinds = util::TypeList<
    domain::sensing::Encoder,
    domain::sensing::Gyroscope,
    domain::sensing::Accelerometer,
    domain::sensing::Magnetometer,
    domain::sensing::Lidar,
    domain::sensing::Camera,
    domain::sensing::LimitSwitch,
    domain::sensing::Attitude,
    domain::sensing::truth::JointPosition,
    domain::sensing::truth::JointVelocity,
    domain::sensing::truth::JointAcceleration,
    domain::sensing::truth::WorldTransform,
    domain::sensing::truth::SpatialVelocity,
    domain::sensing::truth::SpatialAcceleration>;

// Every actuator kind the sim hosts: only parts a real robot has, then the
// truth actuators. A controller is never one; it belongs to whoever drives
// the sim, on the other side of a command.
using ActuatorKinds = util::TypeList<
    domain::actuation::DcMotor,
    domain::actuation::truth::Force,
    domain::actuation::truth::Torque>;

// Every kind the attachments host; each kind's instances are one segment.
using AttachmentKinds = util::ConcatT<SensorKinds, ActuatorKinds>;

// One row per attachment the scene declares, kind by kind, each linked to its
// mount joint's row.
using AttachmentOrdering = policy::ordering::
    ListOrdering<policy::ordering::TopologicalOrdering, AttachmentKinds>;

// What every attachment reads: the sim's clock.
using ClockInput = SimInput<clock::ClockAlgorithm, clock::ClockField::kClock>;

// S at an actuator's joint, to project its effort onto joint coordinates.
using SubspaceInput =
    SimInput<aba::ABAAlgorithm, aba::ABAField::kJointSubspace>;
// The torque half actuators accumulate into, at their joint.
using TorqueTarget =
    SimInput<aba::ABAAlgorithm, aba::ABAField::kJointTorqueNext>;

// Every other Algorithm's field any kind reads, once each, at a mount or, for
// a scanning kind, at every body; which is the running op's business. Own
// inputs are already the attachments' own fields.
using AttachmentInputs = util::UniqueT<ForeignInputsT<util::ConcatT<
    util::TypeList<ClockInput, SubspaceInput, TorqueTarget>,
    util::ApplyT<util::ConcatT, util::TransformT<KindInputs, AttachmentKinds>>,
    util::
        ApplyT<util::ConcatT, util::TransformT<KindScene, AttachmentKinds>>>>>;

namespace detail {

// Whether every kind's inputs and scene inputs can be read at joints.
template <typename Kinds>
inline constexpr bool kKindsOnJoints = false;
template <typename... Kinds>
inline constexpr bool kKindsOnJoints<util::TypeList<Kinds...>> =
    std::conjunction_v<
        std::bool_constant<kOnJoints<KindInputs<Kinds>>>...,
        std::bool_constant<kOnJoints<KindScene<Kinds>>>...>;

}  // namespace detail

// A kind reads its quantities in place at its joint, so each must be bound to a
// shared, joint-ordered field.
static_assert(detail::kKindsOnJoints<AttachmentKinds>);

// Every kind's State record, one per segment.
using AttachmentStates = util::TransformT<KindState, AttachmentKinds>;
// Every kind's Command record, one per segment.
using AttachmentCommands = util::TransformT<KindCommand, AttachmentKinds>;
// Every kind's Output record, one per segment.
using AttachmentOutputs = util::TransformT<KindOutput, AttachmentKinds>;

static_assert(policy::ordering::OrderingPolicyLike<AttachmentOrdering>);

}  // namespace achilles::algorithms::attachment_kinds
