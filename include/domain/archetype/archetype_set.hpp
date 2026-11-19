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

// A scene's archetypes, together: the Archetype data, and everything that
// has to look across all of it -- names are looked up here, and instances
// are numbered here, end to end in archetype order, the same numbering every
// ordering policy and JointLayout use.
class ArchetypeSet {
 public:
  ArchetypeSet() = default;
  explicit ArchetypeSet(std::vector<Archetype> archetypes)
      : archetypes_(std::move(archetypes)) {}
  explicit ArchetypeSet(std::span<const Archetype> archetypes)
      : archetypes_(archetypes.begin(), archetypes.end()) {}

  std::span<const Archetype> All() const { return archetypes_; }

  // `archetype`'s field named `field_name`, or null.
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

  // The local joint index named `joint_name`, or nullopt -- always nullopt
  // for an Archetype built without joint names.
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

  // What's wrong with `address` -- an unknown archetype or joint, or an
  // instance out of range -- or nothing. It names user input, so interface
  // throws on it; the lookups below assert it.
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

  // What's wrong with instance `instance` of the attachment named `name` in
  // `list` -- an unknown name, another list's attachment, or an instance out
  // of range -- or nothing.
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

  // The row `address` lives at in `layout` -- anything with
  // ToSorted(instance, joint), like a JointLayout.
  // Requires: WhyInvalid(address) is empty.
  template <typename Layout>
  std::size_t RowOf(const layout::JointAddress& address, const Layout& layout)
      const {
    const layout::JointRef joint = ResolveJoint(address);
    return layout.ToSorted(joint.instance_index, joint.joint_index);
  }

  // Where instance `instance` of the attachment named `name` sits in `list`:
  // a list numbers its entries archetype by archetype, instance by instance,
  // in each archetype's own declaration order (the order
  // policy::ordering::CollectAttachments gives them rows in).
  // Requires: WhyInvalid(name, instance, list) is empty.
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

  // The attachment named `name`, of `list`.
  // Requires: WhyInvalid(name, 0, list) is empty.
  const layout::JointAttachment& Attachment(
      std::string_view name, std::string_view list
  ) const {
    assert(
        !WhyInvalid(name, 0, list) &&
        "ArchetypeSet: an invalid attachment lookup."
    );
    return Named(archetypes_[LocateAttachment(name).index], name);
  }

  // The row in `layout` of the joint instance `instance` of the attachment
  // named `name` is on: instance i is on instance i of its archetype.
  // Requires: WhyInvalid(name, instance, list) is empty.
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

  // Every joint of every instance, as the address RowOf takes: archetype by
  // archetype, instance by instance, in each archetype's own joint order.
  // None for an Archetype built without joint names.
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

  // Calls fn(field, first_instance, instance_count, joint_count) for each
  // archetype that has a field named `field_name`, with the global index of
  // its first instance.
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

  // Calls fn(attachment, instance, local_instance, entry, stream, archetype)
  // for every attachment of every instance: `archetype` is the archetype
  // carrying it, `instance` is the global index of the archetype instance
  // carrying it and `local_instance` its index among its own archetype's
  // instances (what AttachmentEntry takes), `entry` is where it sits in its
  // list (see AttachmentEntry) and `stream` is its own random stream, drawn
  // from `seed` and its place among every attachment, whatever its list.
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
  layout::JointRef ResolveJoint(const layout::JointAddress& address) const {
    const std::optional<Located> found = Find([&](const Archetype& archetype) {
      return archetype.name == address.archetype;
    });
    assert(!WhyInvalid(address) && "ArchetypeSet: an invalid joint address.");
    const Archetype& archetype = archetypes_[found->index];
    const std::optional<std::size_t> joint =
        JointIndex(archetype, address.joint);
    return {found->first_instance + address.instance, *joint};
  }

  // One archetype by where it sits: its index here, and the global index of
  // its first instance.
  struct Located {
    std::size_t index = 0;
    std::size_t first_instance = 0;
  };

  // Calls fn(archetype, first_instance) for each archetype, with the global
  // index of its first instance: instances are numbered end to end, in
  // archetype order, the numbering JointRef and every ordering use.
  template <typename Fn>
  void ForEachWithFirstInstance(const Fn& fn) const {
    std::size_t first_instance = 0;
    for (const Archetype& archetype : archetypes_) {
      fn(archetype, first_instance);
      first_instance += archetype.root_parents.size();
    }
  }

  // The first archetype `matches` accepts; nullopt if none does.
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

  // The archetype carrying the attachment named `name`, or nullopt.
  std::optional<Located> FindAttachment(std::string_view name) const {
    return Find([&](const Archetype& archetype) {
      return std::ranges::any_of(
          archetype.attachments,
          [&](const layout::JointAttachment& a) { return a.name == name; }
      );
    });
  }

  // The archetype carrying the attachment named `name`, which one must.
  Located LocateAttachment(std::string_view name) const {
    const std::optional<Located> found = FindAttachment(name);
    assert(found.has_value() && "ArchetypeSet: no such attachment.");
    return *found;
  }

  // `archetype`'s attachment named `name`, which it must carry.
  static const layout::JointAttachment& Named(
      const Archetype& archetype, std::string_view name
  ) {
    return *std::ranges::find_if(
        archetype.attachments,
        [&](const layout::JointAttachment& a) { return a.name == name; }
    );
  }

  // What's wrong when `instance` isn't one of `archetype`'s copies -- `what`
  // names the thing looked up -- or nothing.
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

  std::vector<Archetype> archetypes_;
};

}  // namespace achilles::domain::archetype
