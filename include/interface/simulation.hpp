// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Simulation object: load, init, step, and handle lookups.
// Doc: docs/code/interface_simulation.md

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "algorithms/registry.hpp"
#include "algorithms/step_lists.hpp"
#include "domain/actuation/truth_actuator.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/layout/joint_layout.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/seed.hpp"
#include "domain/sensing/truth_sensor.hpp"
#include "domain/topology/joint_topology.hpp"
#include "engine/allocation/sim_allocator.hpp"
#include "interface/archetype_loader.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/attachments.hpp"
#include "interface/integrator.hpp"
#include "interface/sim_config.hpp"
#include "interface/sim_config_loader.hpp"
#include "interface/state_handle.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/gl/gpu.hpp"

namespace achilles::interface {

using domain::layout::JointAddress;

// The truth sensors, by what they read, and truth actuators, by what they push
// with: sim.Sensor<truth::WorldTransform>(...),
// sim.Actuator<truth::Torque>(...).
namespace truth {
using domain::actuation::truth::Force;
using domain::actuation::truth::Torque;
using domain::sensing::truth::JointAcceleration;
using domain::sensing::truth::JointPosition;
using domain::sensing::truth::JointVelocity;
using domain::sensing::truth::SpatialAcceleration;
using domain::sensing::truth::SpatialVelocity;
using domain::sensing::truth::WorldTransform;
}  // namespace truth

// The sim, as a program uses it: load a scene and config, Init(), then Step()
// it, reading sensors and commanding actuators through handles found once.
// Every throw a caller can meet comes from here.
// Example:
//   Simulation sim;
//   sim.LoadArowFile("scene.arow");
//   sim.Init(42);
//   sim.Step(0.002F);
class Simulation {
  // Builds every registered Algorithm's memory.
  using Allocator =
      engine::allocation::SimAllocatorForT<algorithms::RegisteredAlgorithms>;

 public:
  // Which integrator Step() runs (step_lists.hpp says what each is).
  using Integrator = Integrator;

  // Picks the integrator Step() runs; kSemiImplicitEuler by default. Resolves
  // it to its tick once, here, so Step() never branches on it. Valid before or
  // after Init().
  //
  // integrator: the integrator.
  // Example: sim.SetIntegrator(Integrator::kRungeKutta4);
  void SetIntegrator(Integrator integrator) {
    integrator_ = integrator;
    integrator_step_ = StepFnFor(integrator_, config_.contact_solver.solver);
  }

  // Loads the sim config at `path`, and resolves the tick again for the
  // contact solver it names. Never fails: a missing or unreadable file, or a
  // malformed setting, falls back to its default with a warning
  // (LoadSimConfig).
  //
  // path: the sim_config.yaml file.
  // Example: sim.LoadConfigFile("examples/maze/sim_config.yaml");
  void LoadConfigFile(const std::string& path) {
    config_ = LoadSimConfig(path);
    SetIntegrator(integrator_);
  }

  // Loads the scene at `path` and every file it includes, replacing any scene
  // loaded before. Takes effect at the next Init().
  //
  // path: the scene's .arow file.
  // Throws: ArchetypeLoadError for a missing, malformed or inconsistent file.
  // Example: sim.LoadArowFile("examples/maze/maze.arow");
  void LoadArowFile(const std::string& path) {
    archetypes_ = domain::archetype::ArchetypeSet(LoadArchetypes(path));
  }

  // Builds the sim from the loaded .arow and runs its Setup list. Without a
  // seed, a fresh one is drawn, read back with Seed() to reproduce the run. On
  // a throw, the sim is left uninitialized.
  //
  // seed: keys every sensor's noise: the same seed, the same readings.
  // Throws: std::runtime_error before LoadArowFile(); std::invalid_argument for
  // an attachment its kind rejects, or a camera with no GPU to render it.
  // Example: sim.Init(42);
  void Init(std::optional<std::uint64_t> seed = std::nullopt) {
    if (archetypes_.All().empty()) {
      throw std::runtime_error(
          "Simulation::Init() called before Simulation::LoadArowFile() -- no "
          "archetypes loaded."
      );
    }
    seed_ = seed.value_or(GenerateSeed());
    try {
      state_ = Allocator::Build(archetypes_);
      ConfigureAttachments(state_->context, archetypes_, seed_);
      if (HasCamera()) {
        ThrowIfInvalid(util::gl::WhyUnavailable());
        util::gl::ReleaseContext();  // Step() may run on another thread
        ThrowIfInvalid(WhyTooManyMeshes());
      }
      // Model constants derived from the initial state, and every sensor's
      // and actuator's starting state (algorithms::Setup).
      StepIntegrator<algorithms::Setup>(state_->context, config_, 0.0F);
    } catch (...) {
      state_.reset();
      throw;
    }
  }

  // A seed from the system's random source: what Init() uses when given none.
  //
  // Returns: the seed.
  // Example: std::uint64_t seed = Simulation::GenerateSeed();
  static std::uint64_t GenerateSeed() { return domain::random::GenerateSeed(); }

  // The seed the sim was last Init()ed with.
  std::uint64_t Seed() const { return seed_; }

  // Sim time, in s since Init(): the sum of every successful Step()'s dt. 0
  // before Init().
  double Time() const { return Clock().time; }

  // How many Step()s have succeeded since Init().
  std::uint64_t StepCount() const { return Clock().tick; }

  // Advances one tick of the selected integrator. Every integrator starts by
  // swapping actuator torque, so the tick reads exactly what actuators were
  // given since the last Step(), however often it runs ABA.
  //
  // dt: the tick's length, in s.
  // Throws: std::runtime_error before Init().
  // Example: sim.Step(0.002F);
  void Step(algorithms::ScalarOperationT dt) {
    integrator_step_(Context("Step"), config_, dt);
  }

  // The built sim itself, for a caller that means to go around the handles,
  // such as a test. Nothing keeps a write through it consistent, and rows and
  // fields can change; reads go through Sensor() and effort through Actuator()
  // everywhere else.
  //
  // Returns: the context.
  // Throws: std::runtime_error before Init().
  // Example: auto view = sim.Context().ViewFor<ABAView>();
  const algorithms::RegisteredSimContext& Context() const {
    return Context("Context");
  }
  // The archetypes the sim was built from.
  const domain::archetype::ArchetypeSet& Archetypes() const {
    return archetypes_;
  }

  // Instance `instance` of the sensor named `name`, as a handle of kind K.
  // Instance i is mounted on instance i of its archetype.
  //
  // K: the sensor's kind.
  // name: its name in the .arow.
  // instance: which copy.
  // Returns: the handle.
  // Throws: std::runtime_error before Init(); std::invalid_argument for an
  // unknown sensor or instance, or one that isn't a K.
  // Example: auto pose = sim.Sensor<truth::WorldTransform>("body_pose");
  template <domain::attachment::SensorLike K>
  SensorHandle<K> Sensor(std::string_view name, std::size_t instance = 0)
      const {
    const auto& context = Context("Sensor");
    ThrowIfInvalid(archetypes_.WhyInvalid(name, instance, K::kListName));
    return SensorHandle<K>::Find(
        context, archetypes_.AttachmentEntry(name, instance, K::kListName)
    );
  }

  // Instance `instance` of the actuator named `name`, as a handle of kind K.
  // Instance i is on instance i of its archetype.
  //
  // K: the actuator's kind.
  // name: its name in the .arow.
  // instance: which copy.
  // Returns: the handle.
  // Throws: std::runtime_error before Init(); std::invalid_argument for an
  // unknown actuator or instance, or one that isn't a K.
  // Example: auto elbow = sim.Actuator<truth::Torque>("elbow_motor");
  template <domain::attachment::ActuatorLike K>
  ActuatorHandle<K> Actuator(std::string_view name, std::size_t instance = 0)
      const {
    const auto& context = Context("Actuator");
    ThrowIfInvalid(archetypes_.WhyInvalid(name, instance, K::kListName));
    return ActuatorHandle<K>::Find(
        context, archetypes_.AttachmentEntry(name, instance, K::kListName)
    );
  }

  // A raw, unsynchronized handle on a joint's value of S, for debugging and
  // logging (state_handle.hpp). State<const S> reads any listed quantity;
  // State<S> also writes one listed ReadWrite, and doesn't compile for one
  // listed ReadOnly.
  //
  // S: the quantity, const to only read.
  // joint: the joint.
  // Returns: the handle.
  // Throws: std::runtime_error before Init(); std::invalid_argument for an
  // unknown archetype, joint or instance.
  // Example: auto q = sim.State<quantity::JointPosition>({"rig", "pan"});
  template <typename S>
    requires kReadableV<std::remove_const_t<S>>
  StateHandle<S> State(const JointAddress& joint) const {
    static_assert(
        std::is_const_v<S> || kWritableV<std::remove_const_t<S>>,
        "this quantity can only be read (interface/state_quantities.hpp): "
        "ask for State<const S>"
    );
    return StateHandle<S>::At(Context("State"), JointRow(joint, "State"));
  }

  // Every joint of the scene, as State() takes it: archetype by archetype,
  // instance by instance.
  //
  // Returns: the addresses; empty until a .arow is loaded.
  // Example: for (const JointAddress& joint : sim.Joints()) { ... }
  std::vector<JointAddress> Joints() const {
    return archetypes_.JointAddresses();
  }

  // The world's up: against gravity, as base_acceleration's linear part
  // normalized, or +z with no gravity. What a FlyCamera rises along.
  //
  // Returns: a unit vector.
  // Example: Vector3<float> up = sim.Up();
  domain::math::Vector3<float> Up() const {
    // Every lane of the config holds the same value: the first's.
    const auto linear = config_.base_acceleration.Linear();
    const domain::math::Vector3<float> against(
        linear.X().get(0), linear.Y().get(0), linear.Z().get(0)
    );
    const float length = against.Norm();
    return length > 0.0F ? against * (1.0F / length)
                         : domain::math::Vector3<float>(0.0F, 0.0F, 1.0F);
  }

  // Every sensor and actuator the scene declares, one list per kind, each with
  // its handle, name, instance and joint. For a caller keeping every handle,
  // such as a display: one call after Init() has them all, valid until the next
  // Init().
  //
  // Returns: the lists.
  // Throws: std::runtime_error before Init().
  // Example: auto lists = sim.Attachments();
  AttachmentLists Attachments() const {
    const auto& context = Context("Attachments");
    AttachmentLists lists;
    archetypes_.ForEachAttachment(
        seed_,
        [&](const domain::layout::JointAttachment& attachment,
            std::size_t /*instance*/,
            std::size_t local_instance,
            std::size_t entry,
            std::uint64_t /*stream*/,
            const domain::archetype::Archetype& archetype) {
          // Init() configured every attachment, so its kind is registered.
          detail::WithKindNamed(
              detail::AttachmentHandles{},
              attachment.list,
              [&]<typename Handle>() {
                std::get<NamedAttachments<typename Handle::Kind>>(lists)
                    .push_back(
                        {.name = attachment.name,
                         .instance = local_instance,
                         .handle = Handle::Find(context, entry),
                         .joint =
                             {.archetype = archetype.name,
                              .joint =
                                  archetype.joint_names.empty()
                                      ? std::string()
                                      : archetype.joint_names[attachment.joint],
                              .instance = local_instance}}
                    );
              }
          );
        }
    );
    return lists;
  }

 private:
  // The sim's clock.
  //
  // Returns: the clock; a stopped one before Init().
  // Example: double time = Clock().time;
  domain::clock::SimClock Clock() const {
    using algorithms::clock::ClockField;
    using algorithms::clock::ClockView;
    if (!state_.has_value()) {
      return {};
    }
    return state_->context.template ViewFor<ClockView>()
        .template Load<ClockField::kClock, domain::clock::SimClock>(0);
  }

  // Whether any attachment in the scene is a camera.
  //
  // Returns: true if one is.
  // Example: if (HasCamera()) { ... }
  bool HasCamera() const {
    for (const auto& archetype : archetypes_.All()) {
      for (const auto& attachment : archetype.attachments) {
        if (attachment.list == domain::sensing::Camera::kListName) {
          return true;
        }
      }
    }
    return false;
  }

  // What's wrong when the scene has more visible meshes than a camera holds:
  // each body with visual extents is Camera::MeshesFor(its shape) of them.
  //
  // Returns: the reason, or std::nullopt.
  // Example: ThrowIfInvalid(WhyTooManyMeshes());
  std::optional<std::string> WhyTooManyMeshes() const {
    using algorithms::attachment::AttachmentField;
    using algorithms::attachment::AttachmentFieldTraits;
    using domain::sensing::Camera;
    std::size_t meshes = 0;
    for (const auto& archetype : archetypes_.All()) {
      const auto* extents = domain::archetype::ArchetypeSet::FindField(
          archetype,
          AttachmentFieldTraits<AttachmentField::kVisualExtents>::kName
      );
      const auto* shape = domain::archetype::ArchetypeSet::FindField(
          archetype, AttachmentFieldTraits<AttachmentField::kVisualShape>::kName
      );
      if (extents == nullptr) {
        continue;
      }
      const std::size_t joints = archetype.tree_structure.size();
      for (std::size_t i = 0; i < archetype.root_parents.size(); ++i) {
        for (std::size_t j = 0; j < joints; ++j) {
          bool visible = false;
          for (std::size_t leaf = 0; leaf < 3; ++leaf) {
            visible = visible || extents->At(i, j, leaf, joints) != 0.0;
          }
          if (!visible) {
            continue;
          }
          const double code =
              shape == nullptr ? 0.0 : shape->At(i, j, 0, joints);
          meshes += Camera::MeshesFor(
              domain::geometry::ShapeOf(static_cast<float>(code))
          );
        }
      }
    }
    if (meshes > domain::sensing::kCameraMaxInstances) {
      return "the scene has " + std::to_string(meshes) +
             " visible meshes; a camera can see at most " +
             std::to_string(domain::sensing::kCameraMaxInstances) + ".";
    }
    return std::nullopt;
  }

  // Throws for a lookup the user named wrong, if there's a reason.
  //
  // why: the reason, or std::nullopt.
  // Throws: std::invalid_argument with `why`.
  // Example: ThrowIfInvalid(archetypes_.WhyInvalid(joint));
  static void ThrowIfInvalid(const std::optional<std::string>& why) {
    if (why.has_value()) {
      throw std::invalid_argument(*why);
    }
  }

  // A joint's row in every per-joint field.
  //
  // joint: the joint.
  // caller: the public method's name, for the message.
  // Returns: the row.
  // Throws: std::runtime_error before Init(); std::invalid_argument for an
  // unknown joint.
  // Example: std::size_t row = JointRow(joint, "State");
  std::size_t JointRow(const JointAddress& joint, const char* caller) const {
    const auto& layout =
        Context(caller)
            .template LayoutFor<policy::ordering::TopologicalOrdering>();
    ThrowIfInvalid(archetypes_.WhyInvalid(joint));
    return archetypes_.RowOf(joint, layout);
  }

  // The built sim's context, for a call that needs one.
  //
  // caller: the public method's name, for the message.
  // Returns: the context.
  // Throws: std::runtime_error before Init().
  // Example: const auto& context = Context("Sensor");
  const algorithms::RegisteredSimContext& Context(const char* caller) const {
    if (!state_.has_value()) {
      throw std::runtime_error(
          std::string("Simulation::") + caller +
          "() called before Simulation::Init() -- the sim is not yet "
          "initialized."
      );
    }
    return state_->context;
  }

  SimConfig config_;                            // the loaded config
  std::optional<Allocator::State> state_;       // the built sim, after Init()
  domain::archetype::ArchetypeSet archetypes_;  // the loaded scene
  std::uint64_t seed_ = 0;                      // the last Init()'s seed
  // The selected integrator.
  Integrator integrator_ = Integrator::kSemiImplicitEuler;
  // Its tick, for the config's contact solver.
  IntegratorStepFn integrator_step_ = StepFnFor(Integrator::kSemiImplicitEuler);
};

}  // namespace achilles::interface