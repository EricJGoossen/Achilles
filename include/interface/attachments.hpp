// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Configures every declared sensor and actuator at init.

#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_records.hpp"
#include "engine/context/sim_context.hpp"
#include "interface/attachment_handle.hpp"
#include "util/tmp.hpp"

// Turns what the .arow says about a scene's sensors and actuators into the
// built sim. What makes one well formed is its own business (each handle's
// Configure): this only walks them and finds each one's kind.
namespace achilles::interface {

// One sensor or actuator as Simulation::Attachments() lists it: its handle,
// the name and instance Sensor() or Actuator() finds it by, and the joint it's
// attached to, as Simulation::State() finds that joint.
// Example: auto gyros = std::get<NamedAttachments<Gyroscope>>(lists);
template <domain::attachment::AttachmentLike K>
struct NamedAttachment {
  std::string name;                    // as the .arow names it
  std::size_t instance = 0;            // which copy of its archetype
  AttachmentHandle<K> handle;          // reads it, or commands it
  domain::layout::JointAddress joint;  // the joint it's attached to
};

// Every attachment of kind K.
template <domain::attachment::AttachmentLike K>
using NamedAttachments = std::vector<NamedAttachment<K>>;

// Every sensor and actuator of a scene, one list per registered kind, in
// AttachmentKinds order: std::get<NamedAttachments<K>>(lists) is kind K's,
// archetype by archetype, instance by instance.
using AttachmentLists = util::ApplyT<
    std::tuple,
    util::TransformT<
        NamedAttachments,
        algorithms::attachment_kinds::AttachmentKinds>>;

namespace detail {

// Every registered kind's handle type.
using AttachmentHandles = util::
    TransformT<AttachmentHandle, algorithms::attachment_kinds::AttachmentKinds>;

// Calls fn.template operator()<H>() for the handle whose kind is named
// `kind`.
//
// Fn: the callable's type.
// Handles: every handle type.
// kind: a kind's kListName.
// fn: the callable.
// Returns: whether a kind is named `kind`.
// Example: WithKindNamed(AttachmentHandles{}, "lidar", [&]<typename H>() {});
template <typename Fn, typename... Handles>
bool WithKindNamed(
    util::TypeList<Handles...> /*handles*/, std::string_view kind, const Fn& fn
) {
  return (
      (Handles::kListName == kind ? (fn.template operator()<Handles>(), true)
                                  : false) ||
      ...
  );
}

}  // namespace detail

// Configures every attachment of `archetypes`, each with its own random stream
// drawn from `seed`. Run once the sim is allocated and before its Setup list,
// whose InitStep seeds each attachment's state from its configuration.
//
// SimStateT: the SimContext type.
// Archetypes: the archetype set's type.
// sim_state: the sim.
// archetypes: the loaded archetypes.
// seed: the sim's seed.
// Throws: std::invalid_argument for an attachment of no registered kind, and
// whatever its kind's Configure throws.
// Example: ConfigureAttachments(context, archetypes, seed);
template <engine::context::SimContextLike SimStateT, typename Archetypes>
void ConfigureAttachments(
    const SimStateT& sim_state, const Archetypes& archetypes, std::uint64_t seed
) {
  archetypes.ForEachAttachment(
      seed,
      [&](const domain::layout::JointAttachment& attachment,
          std::size_t instance,
          std::size_t /*local_instance*/,
          std::size_t entry,
          std::uint64_t stream,
          const domain::archetype::Archetype& /*archetype*/) {
        const bool known = detail::WithKindNamed(
            detail::AttachmentHandles{},
            attachment.list,
            [&]<typename Handle>() {
              Handle::Configure(sim_state, attachment, instance, entry, stream);
            }
        );
        if (!known) {
          throw std::invalid_argument(
              attachment.key + " '" + attachment.name + "': no " +
              attachment.key + " kind named '" + attachment.list + "'."
          );
        }
      }
  );
}

}  // namespace achilles::interface
