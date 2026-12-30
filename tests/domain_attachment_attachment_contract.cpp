// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetypes for domain/attachment/attachment_contract.hpp: the
// smallest kinds of each shape, each checked against its concept, and the
// real kinds that must keep satisfying them. Compile-time only: every check
// is a static_assert.
#include <string_view>
#include <tuple>

#include "domain/actuation/actuator.hpp"
#include "domain/actuation/dc_motor.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/attachment/attachment_contract.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/lidar.hpp"
#include "domain/sensing/sensor.hpp"

using achilles::domain::actuation::Actuator;
using achilles::domain::actuation::DcMotor;
using achilles::domain::attachment::ActuatorLike;
using achilles::domain::attachment::AttachmentHasInit;
using achilles::domain::attachment::AttachmentHasOutputInit;
using achilles::domain::attachment::AttachmentLike;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::attachment::EffortKind;
using achilles::domain::attachment::NoState;
using achilles::domain::attachment::SceneInputs;
using achilles::domain::attachment::SensorHasScene;
using achilles::domain::attachment::SensorLike;
using achilles::domain::attachment::SimInputs;
using achilles::domain::attachment::detail::KindLike;
using achilles::domain::attachment::detail::StorableLike;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Lidar;
using achilles::domain::sensing::Sensor;
namespace quantity = achilles::domain::attachment::quantity;

namespace {

// Exactly what StorableLike requires: trivially copyable and
// default-constructible.
struct StorableArchetype {
  float value;
};
static_assert(StorableLike<StorableArchetype>);

// Exactly what KindLike requires. Nothing else: no base, so it's neither a
// sensor nor an actuator.
struct KindArchetype {
  static constexpr std::string_view kListName = "kind";
  using State = NoState;
  using Command = StorableArchetype;
  using Output = StorableArchetype;
  struct Params {};
  static constexpr std::tuple<> kSettings{};
};
static_assert(KindLike<KindArchetype>);
static_assert(!AttachmentLike<KindArchetype>);

// Exactly what SensorLike requires: one input, and Read with the parameter
// list it implies.
class SensorArchetype : public Sensor<
                            SensorArchetype,
                            SimInputs<quantity::JointVelocity>,
                            NoState,
                            float> {
 public:
  static constexpr std::string_view kListName = "sensor";
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  void Read(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      NoState* /*state*/,
      float* /*out*/
  ) const {}
};
static_assert(SensorLike<SensorArchetype>);
static_assert(SensorLike<Encoder>);

// Exactly what ActuatorLike requires: an effort kind, an output with an
// effort, and Drive with the parameter list it implies.
struct ActuatorArchetypeOutput {
  float effort;
};
class ActuatorArchetype : public Actuator<
                              ActuatorArchetype,
                              SimInputs<>,
                              NoState,
                              StorableArchetype,
                              ActuatorArchetypeOutput> {
 public:
  static constexpr std::string_view kListName = "actuator";
  static constexpr EffortKind kEffort = EffortKind::kAngular;
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  void Drive(
      const AttachmentTick& /*tick*/,
      StorableArchetype* /*command*/,
      NoState* /*state*/,
      ActuatorArchetypeOutput* /*out*/
  ) const {}
};
static_assert(ActuatorLike<ActuatorArchetype>);
static_assert(ActuatorLike<DcMotor>);
static_assert(!SensorLike<ActuatorArchetype>);

// AttachmentLike is either shape, so the smallest of the two is its
// archetype.
using AttachmentArchetype = SensorArchetype;
static_assert(AttachmentLike<AttachmentArchetype>);
static_assert(AttachmentLike<ActuatorArchetype>);

// Exactly what AttachmentHasInit requires: a sensor with Initialize.
class AttachmentHasInitArchetype : public Sensor<
                                       AttachmentHasInitArchetype,
                                       SimInputs<quantity::JointVelocity>,
                                       NoState,
                                       float> {
 public:
  static constexpr std::string_view kListName = "initialized";
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  void Read(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      NoState* /*state*/,
      float* /*out*/
  ) const {}
  void Initialize(const AttachmentTick& /*tick*/, NoState* /*state*/) const {}
};
static_assert(AttachmentHasInit<AttachmentHasInitArchetype>);
static_assert(!AttachmentHasInit<SensorArchetype>);

// Exactly what AttachmentHasOutputInit requires: a sensor with
// InitializeOutput.
class AttachmentHasOutputInitArchetype : public Sensor<
                                             AttachmentHasOutputInitArchetype,
                                             SimInputs<quantity::JointVelocity>,
                                             NoState,
                                             float> {
 public:
  static constexpr std::string_view kListName = "output_initialized";
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  void Read(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      NoState* /*state*/,
      float* /*out*/
  ) const {}
  void InitializeOutput(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      float* /*out*/
  ) const {}
};
static_assert(AttachmentHasOutputInit<AttachmentHasOutputInitArchetype>);
static_assert(!AttachmentHasOutputInit<SensorArchetype>);

// Exactly what SensorHasScene requires: a sensor with a Scene and an Observe
// taking its inputs, then its scene's.
class SensorHasSceneArchetype : public Sensor<
                                    SensorHasSceneArchetype,
                                    SimInputs<quantity::JointVelocity>,
                                    NoState,
                                    float> {
 public:
  static constexpr std::string_view kListName = "scanning";
  using Scene = SceneInputs<quantity::VisualPose>;
  struct Params {};
  static constexpr std::tuple<> kSettings{};

  void Read(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      NoState* /*state*/,
      float* /*out*/
  ) const {}
  void Observe(
      const AttachmentTick& /*tick*/,
      const quantity::JointVelocity::Value& /*qd*/,
      const quantity::VisualPose::Value& /*pose*/,
      NoState* /*state*/
  ) const {}
};
static_assert(SensorHasScene<SensorHasSceneArchetype>);
static_assert(SensorHasScene<Lidar>);
static_assert(!SensorHasScene<SensorArchetype>);

}  // namespace
