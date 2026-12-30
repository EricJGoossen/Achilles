// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Every archetype together: name lookups and instance numbering.
// Doc: docs/code/domain_archetype_archetype_set.md

#pragma once

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/layout/joint_records.hpp"
#include "domain/random/counter_rng.hpp"

namespace achilles::domain::archetype {

// A scene's archetypes together, and everything that looks across them: names
// are looked up here, and instances numbered here, end to end in archetype
// order -- the numbering every ordering and JointLayout use.
// Example: std::size_t row = archetypes.RowOf({"arm", "elbow", 1}, layout);
class ArchetypeSet {
 public:
  ArchetypeSet() = default;
  // Takes the scene's archetypes, in load order.
  //
  // archetypes: every archetype.
  // Example: ArchetypeSet set(LoadArchetypes(path));
  explicit ArchetypeSet(std::vector<Archetype> archetypes)
      : archetypes_(std::move(archetypes)) {}
  // Copies the scene's archetypes, in load order.
  //
  // archetypes: every archetype.
  // Example: ArchetypeSet set(std::span(archetypes));
  explicit ArchetypeSet(std::span<const Archetype> archetypes)
      : archetypes_(archetypes.begin(), archetypes.end()) {}

  // Every archetype, in load order.
  std::span<const Archetype> All() const { return archetypes_; }

  // An archetype's field by name.
  //
  // archetype: the archetype.
  // field_name: the field's kName.
  // Returns: the field, or null if it has none by that name.
  // Example: auto* f = ArchetypeSet::FindField(a, "joint_velocity");
  static const layout::JointField* FindField(
      const Archetype& archetype, std::string_view field_name
  ) {
    for (const layout::JointField& field : archetype.fields) {
      if (field.name == field_name) {
        return &field;
      }
    }
    return nullptr;
  }

  // An archetype's joint by name.
  //
  // archetype: the archetype.
  // joint_name: the joint's name.
  // Returns: its local index, or nothing -- always nothing for an archetype
  //   built without joint names.
  // Example: auto j = ArchetypeSet::JointIndex(arm, "elbow");
  static std::optional<std::size_t> JointIndex(
      const Archetype& archetype, std::string_view joint_name
  ) {
    for (std::size_t j = 0; j < archetype.joint_names.size(); ++j) {
      if (archetype.joint_names[j] == joint_name) {
        return j;
      }
    }
    return std::nullopt;
  }

  // What's wrong with a joint address: an unknown archetype or joint, or an
  // instance out of range. It names user input, so interface throws on it, and
  // the lookups below assert it.
  //
  // address: the joint, by name.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = set.WhyInvalid(address)) { throw ...; }
  std::optional<std::string> WhyInvalid(const layout::JointAddress& address
  ) const {
    const std::optional<Located> found = Find([&](const Archetype& archetype) {
      return archetype.name == address.archetype;
    });
    if (!found.has_value()) {
      return "no archetype named '" + address.archetype + "'.";
    }
    const Archetype& archetype = archetypes_[found->index];
    if (!JointIndex(archetype, address.joint).has_value()) {
      return "archetype '" + address.archetype + "' has no joint named '" +
             address.joint + "'.";
    }
    return WhyInvalidInstance(
        archetype, address.instance, "archetype '" + address.archetype + "'"
    );
  }

  // What's wrong with an attachment lookup: an unknown name, another list's
  // attachment, or an instance out of range.
  //
  // name: the attachment's name.
  // instance: which instance of it.
  // list: the kind's kListName it's looked up as.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = set.WhyInvalid("gyro", 2, "gyroscope")) { ... }
  std::optional<std::string> WhyInvalid(
      std::string_view name, std::size_t instance, std::string_view list
  ) const {
    const std::optional<Located> found = FindAttachment(name);
    if (!found.has_value()) {
      return "nothing is attached under the name '" + std::string(name) + "'.";
    }
    const Archetype& archetype = archetypes_[found->index];
    const layout::JointAttachment& attachment = Named(archetype, name);
    if (attachment.list != list) {
      return "'" + std::string(name) + "' is a '" + attachment.list +
             "', not a '" + std::string(list) + "'.";
    }
    return WhyInvalidInstance(
        archetype, instance, "'" + std::string(name) + "'"
    );
  }

  // The row a joint lives at.
  //
  // Layout: anything with ToSorted(instance, joint), like a JointLayout.
  // address: the joint, by name.
  // layout: the ordering's layout.
  // Returns: its row.
  // Requires: WhyInvalid(address) is empty.
  // Example: std::size_t row = set.RowOf({"arm", "elbow", 0}, layout);
  template <typename Layout>
  std::size_t RowOf(const layout::JointAddress& address, const Layout& layout)
      const {
    const layout::JointRef joint = ResolveJoint(address);
    return layout.ToSorted(joint.instance_index, joint.joint_index);
  }

  // Where an attachment's instance sits in its list: a list numbers its entries
  // archetype by archetype, instance by instance, in each archetype's own
  // declaration order (policy::ordering::CollectAttachments).
  //
  // name: the attachment's name.
  // instance: which instance of it.
  // list: its kind's kListName.
  // Returns: its entry.
  // Requires: WhyInvalid(name, instance, list) is empty.
  // Example: std::size_t entry = set.AttachmentEntry("gyro", 1, "gyroscope");
  std::size_t AttachmentEntry(
      std::string_view name, std::size_t instance, std::string_view list
  ) const {
    assert(
        !WhyInvalid(name, instance, list) &&
        "ArchetypeSet: an invalid attachment lookup."
    );
    const Located found = LocateAttachment(name);
    const Archetype& archetype = archetypes_[found.index];

    const std::span<const layout::JointAttachment> own = archetype.attachments;
    const layout::JointAttachment* target = &Named(archetype, name);
    const auto in_list = [&](const layout::JointAttachment& a) {
      return a.list == list;
    };
    // Entries of this list before this archetype, then before this instance
    // of it, then before this attachment within the instance.
    std::size_t entry = 0;
    for (std::size_t i = 0; i < found.index; ++i) {
      entry += archetypes_[i].root_parents.size() *
               static_cast<std::size_t>(
                   std::ranges::count_if(archetypes_[i].attachments, in_list)
               );
    }
    entry += instance *
             static_cast<std::size_t>(std::ranges::count_if(own, in_list));
    entry +=
        static_cast<std::size_t>(std::count_if(own.data(), target, in_list));
    return entry;
  }

  // An attachment by name.
  //
  // name: its name.
  // list: its kind's kListName.
  // Returns: the attachment.
  // Requires: WhyInvalid(name, 0, list) is empty.
  // Example: const auto& gyro = set.Attachment("gyro", "gyroscope");
  const layout::JointAttachment& Attachment(
      std::string_view name, std::string_view list
  ) const {
    assert(
        !WhyInvalid(name, 0, list) &&
        "ArchetypeSet: an invalid attachment lookup."
    );
    return Named(archetypes_[LocateAttachment(name).index], name);
  }

  // The row of the joint an attachment's instance is on: instance i is on
  // instance i of its archetype.
  //
  // Layout: anything with ToSorted(instance, joint).
  // name: its name.
  // instance: which instance of it.
  // list: its kind's kListName.
  // layout: the joint ordering's layout.
  // Returns: the joint's row.
  // Requires: WhyInvalid(name, instance, list) is empty.
  // Example: std::size_t row = set.AttachmentRow("gyro", 0, kind, layout);
  template <typename Layout>
  std::size_t AttachmentRow(
      std::string_view name,
      std::size_t instance,
      std::string_view list,
      const Layout& layout
  ) const {
    assert(
        !WhyInvalid(name, instance, list) &&
        "ArchetypeSet: an invalid attachment lookup."
    );
    const Located found = LocateAttachment(name);
    const Archetype& archetype = archetypes_[found.index];
    return layout.ToSorted(
        found.first_instance + instance, Named(archetype, name).joint
    );
  }

  // Every joint of every instance, as RowOf takes it: archetype by archetype,
  // instance by instance, in each archetype's joint order. None for an
  // archetype built without joint names.
  //
  // Returns: the addresses.
  // Example: for (const auto& joint : set.JointAddresses()) { ... }
  std::vector<layout::JointAddress> JointAddresses() const {
    std::vector<layout::JointAddress> addresses;
    for (const Archetype& archetype : archetypes_) {
      for (std::size_t instance = 0; instance < archetype.root_parents.size();
           ++instance) {
        for (const std::string& joint : archetype.joint_names) {
          addresses.push_back(
              {.archetype = archetype.name, .joint = joint, .instance = instance
              }
          );
        }
      }
    }
    return addresses;
  }

  // Visits each archetype with a field named `field_name`.
  //
  // Fn: callable as fn(field, first_instance, instance_count, joint_count).
  // field_name: the field's kName.
  // fn: called once per such archetype, with its first instance's global index.
  // Example: set.ForEachField("joint_velocity", [&](const auto& f, ...) {});
  template <typename Fn>
  void ForEachField(std::string_view field_name, const Fn& fn) const {
    ForEachWithFirstInstance([&](const Archetype& archetype,
                                 std::size_t first_instance) {
      if (const layout::JointField* field = FindField(archetype, field_name)) {
        fn(*field,
           first_instance,
           archetype.root_parents.size(),
           archetype.tree_structure.size());
      }
    });
  }

  // Visits every attachment of every instance, with its own random stream.
  //
  // Fn: callable as fn(attachment, instance, local_instance, entry, stream,
  //   archetype): `instance` the carrying instance's global index,
  //   `local_instance` its index in its archetype, `entry` its place in its
  //   list (AttachmentEntry), `stream` drawn from `seed` and its place among
  //   every attachment.
  // seed: the sim's seed.
  // fn: called once per attachment instance.
  // Example: set.ForEachAttachment(seed, [&](const auto& a, auto...) {});
  template <typename Fn>
  void ForEachAttachment(std::uint64_t seed, const Fn& fn) const {
    std::unordered_map<std::string_view, std::size_t> entries;
    std::uint64_t index = 0;
    ForEachWithFirstInstance([&](const Archetype& archetype,
                                 std::size_t first_instance) {
      for (std::size_t i = 0; i < archetype.root_parents.size(); ++i) {
        for (const layout::JointAttachment& attachment :
             archetype.attachments) {
          fn(attachment,
             first_instance + i,
             i,
             entries[attachment.list]++,
             random::StreamKey(seed, index++),
             archetype);
        }
      }
    });
  }

 private:
  // A joint address as a global instance and local joint.
  //
  // address: the joint, by name.
  // Returns: the joint, by number.
  // Requires: WhyInvalid(address) is empty.
  // Example: layout::JointRef joint = ResolveJoint(address);
  layout::JointRef ResolveJoint(const layout::JointAddress& address) const {
    const std::optional<Located> found = Find([&](const Archetype& archetype) {
      return archetype.name == address.archetype;
    });
    assert(!WhyInvalid(address) && "ArchetypeSet: an invalid joint address.");
    assert(found.has_value() && "ArchetypeSet: no such archetype.");
    const Archetype& archetype = archetypes_[found->index];
    const std::optional<std::size_t> joint =
        JointIndex(archetype, address.joint);
    assert(joint.has_value() && "ArchetypeSet: no such joint.");
    return {found->first_instance + address.instance, *joint};
  }

  // One archetype by where it sits.
  // Example: Located found = LocateAttachment("gyro");
  struct Located {
    std::size_t index = 0;           // its index in the set
    std::size_t first_instance = 0;  // its first instance's global index
  };

  // Visits each archetype with its first instance's global index.
  //
  // Fn: callable as fn(archetype, first_instance).
  // fn: called once per archetype, in load order.
  // Example: ForEachWithFirstInstance([&](const Archetype& a, auto first) {});
  template <typename Fn>
  void ForEachWithFirstInstance(const Fn& fn) const {
    std::size_t first_instance = 0;
    for (const Archetype& archetype : archetypes_) {
      fn(archetype, first_instance);
      first_instance += archetype.root_parents.size();
    }
  }

  // The first archetype `matches` accepts.
  //
  // Pred: callable as matches(archetype) -> bool.
  // matches: the test.
  // Returns: where it is, or nothing.
  // Example: auto found = Find([&](const auto& a) { return a.name == n; });
  template <typename Pred>
  std::optional<Located> Find(Pred matches) const {
    std::optional<Located> found;
    std::size_t index = 0;
    ForEachWithFirstInstance([&](const Archetype& archetype,
                                 std::size_t first_instance) {
      if (!found.has_value() && matches(archetype)) {
        found = Located{index, first_instance};
      }
      ++index;
    });
    return found;
  }

  // The archetype carrying the attachment named `name`.
  //
  // name: the attachment's name.
  // Returns: where it is, or nothing.
  // Example: if (auto found = FindAttachment("gyro")) { ... }
  std::optional<Located> FindAttachment(std::string_view name) const {
    return Find([&](const Archetype& archetype) {
      return std::ranges::any_of(
          archetype.attachments,
          [&](const layout::JointAttachment& a) { return a.name == name; }
      );
    });
  }

  // The archetype carrying the attachment named `name`, which one must.
  //
  // name: the attachment's name.
  // Returns: where it is.
  // Requires: some archetype carries it.
  // Example: Located found = LocateAttachment("gyro");
  Located LocateAttachment(std::string_view name) const {
    const std::optional<Located> found = FindAttachment(name);
    assert(found.has_value() && "ArchetypeSet: no such attachment.");
    return *found;
  }

  // An archetype's attachment by name, which it must carry.
  //
  // archetype: the archetype.
  // name: the attachment's name.
  // Returns: the attachment.
  // Requires: it carries one by that name.
  // Example: const auto& gyro = Named(arm, "gyro");
  static const layout::JointAttachment& Named(
      const Archetype& archetype, std::string_view name
  ) {
    return *std::ranges::find_if(
        archetype.attachments,
        [&](const layout::JointAttachment& a) { return a.name == name; }
    );
  }

  // What's wrong when `instance` isn't one of an archetype's copies.
  //
  // archetype: the archetype.
  // instance: the instance looked up.
  // what: names the thing looked up, for the message.
  // Returns: what's wrong, or nothing.
  // Example: return WhyInvalidInstance(arm, 3, "'gyro'");
  static std::optional<std::string> WhyInvalidInstance(
      const Archetype& archetype, std::size_t instance, const std::string& what
  ) {
    if (instance >= archetype.root_parents.size()) {
      return what + " has " + std::to_string(archetype.root_parents.size()) +
             " instance(s); instance " + std::to_string(instance) +
             " is out of range.";
    }
    return std::nullopt;
  }

  std::vector<Archetype> archetypes_;  // in load order
};

}  // namespace achilles::domain::archetype
