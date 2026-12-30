// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Admits a pair when each body's collision group is in the other's mask.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "domain/archetype/archetype.hpp"
#include "policy/filter/base_filter.hpp"

namespace achilles::policy::filter {

// Guarantees Fields names the two archetype fields a GroupMaskFilter reads:
// kGroup, the set of groups a row belongs to, and kMask, the set it pairs
// with -- each one integer bitmask per joint.
template <typename Fields>
concept GroupMaskFieldsLike = requires {
  { Fields::kGroup } -> std::convertible_to<std::string_view>;
  { Fields::kMask } -> std::convertible_to<std::string_view>;
};

// A PairOrdering filter, Bullet-style: two rows pair when each one's group
// intersects the other's mask. Every instance shares its archetype's values,
// so instance 0's stand for all; a joint given no group pairs with nothing.
// Example: using Pairs = PairOrdering<Topological, GroupMaskFilter<Tags>>;
template <GroupMaskFieldsLike Fields>
struct GroupMaskFilter {
  // One row's key: its group and mask bits.
  // Example: Groups{.group = 1, .mask = 2}
  struct Groups {
    std::uint64_t group = 0;  // the groups it's in
    std::uint64_t mask = 0;   // the groups it pairs with
  };

  // One row's key, read once per row.
  //
  // archetype: its archetype.
  // joint: its joint, local to the archetype.
  // Returns: its group and mask.
  // Example: auto key = Filter::Key(archetype, joint);
  static Groups Key(
      const domain::archetype::Archetype& archetype, std::size_t joint
  ) {
    return {
        Bits(archetype, Fields::kGroup, joint),
        Bits(archetype, Fields::kMask, joint)
    };
  }

  // Whether two rows pair: each one's group meets the other's mask.
  //
  // a: one row's key.
  // b: the other's.
  // Returns: whether they pair.
  // Example: if (Filter::Admits(ka, kb)) { ... }
  static bool Admits(const Groups& a, const Groups& b) {
    return (a.group & b.mask) != 0 && (b.group & a.mask) != 0;
  }

 private:
  // A joint's bitmask field, from instance 0.
  //
  // archetype: its archetype.
  // name: the field's kName.
  // joint: the joint.
  // Returns: the bits, or 0 if the archetype has no such field.
  // Example: Bits(archetype, Fields::kGroup, joint)
  static std::uint64_t Bits(
      const domain::archetype::Archetype& archetype,
      std::string_view name,
      std::size_t joint
  ) {
    for (const domain::layout::JointField& field : archetype.fields) {
      if (field.name == name) {
        return static_cast<std::uint64_t>(
            field.At(0, joint, 0, archetype.tree_structure.size())
        );
      }
    }
    return 0;
  }
};

}  // namespace achilles::policy::filter
