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
#include "util/io.hpp"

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

class Simulation {
  using Allocator =
      engine::allocation::SimAllocatorForT<algorithms::RegisteredAlgorithms>;

 public:
  // See algorithms/step_lists.hpp for what each one is.
  using Integrator = Integrator;

  // kSemiImplicitEuler by default. Resolves `integrator` to its tick once,
  // here, so Step() itself never branches on which integrator is selected.
  // Valid before or after Init().
  void SetIntegrator(Integrator integrator) {
    integrator_step_ = StepFnFor(integrator);
  }

  bool LoadConfigFile(const std::string& path) {
    try {
      config_ = LoadSimConfig(path);
    } catch (const std::exception& e) {
      return util::Warning("Failed to read config from file", e.what());
    }
    return true;
  }

  bool LoadArowFile(const std::string& path) {
    try {
      archetypes_ = domain::archetype::ArchetypeSet(LoadArchetypes(path));
    } catch (const std::exception& e) {
      return util::Warning("Failed to load world from file", e.what());
    }
    return true;
  }

  // Builds the sim from the loaded .arow and runs its Setup list. `seed`
  // keys every sensor's noise -- the same seed gives the same readings, run
  // after run; without one, a fresh seed is drawn (GenerateSeed) and can be
  // read back with Seed() to reproduce the run.
  bool Init(std::optional<std::uint64_t> seed = std::nullopt) {
    if (archetypes_.All().empty()) {
      return util::Warning(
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
        ThrowIfInvalid(WhyTooManyMeshes());
      }
    } catch (const std::exception& e) {
      state_.reset();
      return util::Warning("Simulation allocation failed", e.what());
    }
    // Model constants derived from the initial state, and every sensor's
    // and actuator's starting state (algorithms::Setup).
    return RunStepList(&StepIntegrator<algorithms::Setup>, 0.0F);
  }

  // A seed drawn from the system's random source -- what Init() uses when
  // it's given none.
  static std::uint64_t GenerateSeed() { return domain::random::GenerateSeed(); }

  // The seed the sim was last Init()ed with.
  std::uint64_t Seed() const { return seed_; }

  // Sim time, in seconds since Init(): the sum of every dt a successful
  // Step() advanced over (domain::SimClock). 0 before Init().
  double Time() const { return Clock().time; }

  // How many Step()s have succeeded since Init().
  std::uint64_t StepCount() const { return Clock().tick; }

  // Advances the physics by one tick of the selected integrator (see
  // SetIntegrator) over `dt`. Returns false (after warning) if the sim isn't
  // initialized or the step throws.
  //
  // Every integrator starts by swapping actuator torque
  // (aba::SwapTorqueStep), so the tick reads exactly what actuators
  // Apply()ed since the previous Step() -- however many times its step list
  // evaluates ABA.
  bool Step(algorithms::ScalarOperationT dt) {
    return RunStepList(integrator_step_, dt);
  }

  // The built sim itself, and the archetypes it was built from -- for a
  // caller that really means to go around the handles (and a test checking
  // what they're built on). Nothing here keeps a write consistent with the
  // rest of the sim, and rows and fields can change: reads go through
  // Sensor() and effort through Actuator() everywhere else. Context()
  // throws std::runtime_error before Init().
  const algorithms::RegisteredSimContext& Context() const {
    return Context("Context");
  }
  const domain::archetype::ArchetypeSet& Archetypes() const {
    return archetypes_;
  }

  // Instance `instance` of the sensor named `name`, as a handle of its kind
  // K -- e.g. Sensor<truth::WorldTransform>("body_pose"). Instance i is the
  // one mounted on instance i of the archetype it's attached to. Throws
  // std::runtime_error before Init(), std::invalid_argument for an unknown
  // sensor or instance, or one that isn't a K.
  template <domain::attachment::SensorLike K>
  SensorHandle<K> Sensor(std::string_view name, std::size_t instance = 0)
      const {
    const auto& context = Context("Sensor");
    ThrowIfInvalid(archetypes_.WhyInvalid(name, instance, K::kListName));
    return SensorHandle<K>::Find(
        context, archetypes_.AttachmentEntry(name, instance, K::kListName)
    );
  }

  // Instance `instance` of the actuator named `name`, as a handle of its kind
  // K -- e.g. Actuator<truth::Torque>("elbow_motor"). Instance i is the one on
  // instance i of the archetype it's attached to. Throws std::runtime_error
  // before Init(), std::invalid_argument for an unknown actuator or instance,
  // or one that isn't a K.
  template <domain::attachment::ActuatorLike K>
  ActuatorHandle<K> Actuator(std::string_view name, std::size_t instance = 0)
      const {
    const auto& context = Context("Actuator");
    ThrowIfInvalid(archetypes_.WhyInvalid(name, instance, K::kListName));
    return ActuatorHandle<K>::Find(
        context, archetypes_.AttachmentEntry(name, instance, K::kListName)
    );
  }

  // A raw handle on joint `joint`'s value of quantity S, for debugging and
  // logging: unsynchronized, read in place (interface/state_handle.hpp).
  // State<const S> reads any quantity a state handle reaches
  // (interface/state_quantities.hpp); State<S> writes it too, for
  // one listed ReadWrite -- one listed ReadOnly doesn't compile writable.
  // E.g. State<quantity::JointPosition>({"rig", "pan"}). Throws
  // std::runtime_error before Init(), std::invalid_argument for an unknown
  // archetype, joint or instance.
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

  // Every joint of the scene, as the address State() takes:
  // archetype by archetype, instance by instance. Empty until a .arow is
  // loaded.
  std::vector<JointAddress> Joints() const {
    return archetypes_.JointAddresses();
  }

  // The world's up: straight against gravity -- the base's acceleration
  // (base_acceleration, minus gravity), as a unit vector -- or +z for a world
  // without gravity. What a FlyCamera rises along.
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

  // Every sensor and actuator the scene declares, one list per kind (see
  // AttachmentLists), each with its handle, the name and instance Sensor() or
  // Actuator() would find it by, and the joint it's attached to. For a caller
  // that keeps every handle, such as a display: the .arow declares them all, so
  // one call after Init() has each one, and the handles stay valid until the
  // next Init(). Throws std::runtime_error before Init().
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
  // The sim's clock; a stopped one before Init().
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

  // What's wrong when the scene has more visible meshes than one camera can
  // hold, or nothing: every body with visual extents is
  // Camera::MeshesFor(its shape) of them.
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

  // Throws std::invalid_argument with `why`, if there is one: a lookup the
  // user named wrong.
  static void ThrowIfInvalid(const std::optional<std::string>& why) {
    if (why.has_value()) {
      throw std::invalid_argument(*why);
    }
  }

  // The row of joint `joint` in every field kept per joint. Throws as
  // Context(caller) does, and std::invalid_argument for an unknown joint.
  std::size_t JointRow(const JointAddress& joint, const char* caller) const {
    const auto& layout =
        Context(caller)
            .template LayoutFor<policy::ordering::TopologicalOrdering>();
    ThrowIfInvalid(archetypes_.WhyInvalid(joint));
    return archetypes_.RowOf(joint, layout);
  }

  // The built sim's context, for a call that needs one; throws before
  // Init().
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

  // Runs one pass of a step list (`step`, an IntegratorStepFn) over this
  // sim's state: a tick (Step) or the one-time Setup list (Init).
  bool RunStepList(IntegratorStepFn step, algorithms::ScalarOperationT dt) {
    if (!state_.has_value()) {
      return util::Warning(
          "Simulation step list run before Simulation::Init() -- "
          "the sim is not yet initialized."
      );
    }
    try {
      step(state_->context, config_, dt);
    } catch (const std::exception& e) {
      return util::Warning("Simulation step failed", e.what());
    }
    return true;
  }

  SimConfig config_;
  std::optional<Allocator::State> state_;
  domain::archetype::ArchetypeSet archetypes_;
  std::uint64_t seed_ = 0;
  IntegratorStepFn integrator_step_ = StepFnFor(Integrator::kSemiImplicitEuler);
};

}  // namespace achilles::interface