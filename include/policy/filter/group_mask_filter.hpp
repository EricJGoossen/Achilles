// Admits a pair when each body's collision group is in the other's mask.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "domain/archetype/archetype.hpp"
#include "policy/filter/base_filter.hpp"

namespace achilles::policy::filter {

// Names the two archetype fields a GroupMaskFilter reads: Fields::kGroup,
// the set of groups a row belongs to, and Fields::kMask, the set of groups
// it pairs with -- each one integer bitmask per joint.
template <typename Fields>
concept GroupMaskFieldsLike = requires {
  { Fields::kGroup } -> std::convertible_to<std::string_view>;
  { Fields::kMask } -> std::convertible_to<std::string_view>;
};

// A PairOrdering filter (policy/ordering/pair_ordering.hpp), Bullet-style: two
// rows pair when each one's group intersects the other's mask. Every instance
// of an archetype shares its joints' values, so instance 0's stand for all of
// them; a joint whose archetype gives no group pairs with nothing.
template <GroupMaskFieldsLike Fields>
struct GroupMaskFilter {
  struct Groups {
    std::uint64_t group = 0;
    std::uint64_t mask = 0;
  };

  static Groups Key(
      const domain::archetype::Archetype& archetype, std::size_t joint
  ) {
    return {
        Bits(archetype, Fields::kGroup, joint),
        Bits(archetype, Fields::kMask, joint)
    };
  }

  static bool Admits(const Groups& a, const Groups& b) {
    return (a.group & b.mask) != 0 && (b.group & a.mask) != 0;
  }

 private:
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
