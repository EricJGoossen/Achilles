// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for interface/simulation.hpp.

#include "interface/simulation.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/step_lists.hpp"
#include "domain/archetype/archetype.hpp"
#include "domain/archetype/archetype_set.hpp"
#include "domain/geometry/visual_shape.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/camera.hpp"
#include "interface/archetype_loader.hpp"
#include "interface/attachments.hpp"
#include "interface/integrator.hpp"
#include "interface/sim_config_loader.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/gl/gpu.hpp"

namespace achilles::interface {

void Simulation::LoadConfigFile(const std::string& path) {
  config_ = LoadSimConfig(path);
  SetIntegrator(integrator_);
}

void Simulation::LoadArowFile(const std::string& path) {
  archetypes_ = domain::archetype::ArchetypeSet(LoadArchetypes(path));
}

void Simulation::Init(std::optional<std::uint64_t> seed) {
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

std::vector<JointAddress> Simulation::Joints() const {
  return archetypes_.JointAddresses();
}

domain::math::Vector3<float> Simulation::Up() const {
  // Every lane of the config holds the same value: the first's.
  const auto linear = config_.base_acceleration.Linear();
  const domain::math::Vector3<float> against(
      linear.X().get(0), linear.Y().get(0), linear.Z().get(0)
  );
  const float length = against.Norm();
  return length > 0.0F ? against * (1.0F / length)
                       : domain::math::Vector3<float>(0.0F, 0.0F, 1.0F);
}

AttachmentLists Simulation::Attachments() const {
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

bool Simulation::HasCamera() const {
  for (const auto& archetype : archetypes_.All()) {
    for (const auto& attachment : archetype.attachments) {
      if (attachment.list == domain::sensing::Camera::kListName) {
        return true;
      }
    }
  }
  return false;
}

std::optional<std::string> Simulation::WhyTooManyMeshes() const {
  using algorithms::attachment::AttachmentField;
  using algorithms::attachment::AttachmentFieldTraits;
  using domain::sensing::Camera;
  std::size_t meshes = 0;
  for (const auto& archetype : archetypes_.All()) {
    const auto* extents = domain::archetype::ArchetypeSet::FindField(
        archetype, AttachmentFieldTraits<AttachmentField::kVisualExtents>::kName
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
        const double code = shape == nullptr ? 0.0 : shape->At(i, j, 0, joints);
        meshes +=
            Camera::MeshesFor(domain::geometry::ShapeOf(static_cast<float>(code)
            ));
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

std::size_t Simulation::JointRow(const JointAddress& joint, const char* caller)
    const {
  const auto& layout =
      Context(caller).template LayoutFor<policy::ordering::TopologicalOrdering>(
      );
  ThrowIfInvalid(archetypes_.WhyInvalid(joint));
  return archetypes_.RowOf(joint, layout);
}

}  // namespace achilles::interface
