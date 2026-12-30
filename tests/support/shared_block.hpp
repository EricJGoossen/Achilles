// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A compile-time check that two Algorithms' fields are one block: what every
// algorithms/*_data.hpp test asserts of the fields it shares with another
// Algorithm.

#pragma once

#include <type_traits>

#include "engine/binding.hpp"

namespace achilles::test_support {

// Whether field FA of (EnumA, TraitsA) and field FB of (EnumB, TraitsB) are
// one block: both shared through the same slot, with the same assembler,
// ordering, indexing and layout. SimAllocator asserts the shape agrees at
// Build; this catches a field that names the wrong slot, or none, at
// compile time, which Build can't.
// Example: static_assert(SameBlock<EulerField, EulerFieldTraits,
//              EulerField::kJointVelocity, ABAField, ABAFieldTraits,
//              ABAField::kJointVelocity>::value);
template <
    typename EnumA,
    template <EnumA>
    class TraitsA,
    EnumA FA,
    typename EnumB,
    template <EnumB>
    class TraitsB,
    EnumB FB>
struct SameBlock : std::false_type {};

// Both fields shared: one block when every part of their shape agrees.
// Example: SameBlock<E, T, E::kQ, A, ATraits, A::kQ>::value
template <
    typename EnumA,
    template <EnumA>
    class TraitsA,
    EnumA FA,
    typename EnumB,
    template <EnumB>
    class TraitsB,
    EnumB FB>
  requires(engine::FieldHasSlot<EnumA, TraitsA, FA> && engine::FieldHasSlot<EnumB, TraitsB, FB>)
struct SameBlock<EnumA, TraitsA, FA, EnumB, TraitsB, FB>
    : std::bool_constant<
          std::is_same_v<
              typename TraitsA<FA>::SharedAs,
              typename TraitsB<FB>::SharedAs> &&
          std::is_same_v<
              typename TraitsA<FA>::Assembler,
              typename TraitsB<FB>::Assembler> &&
          std::is_same_v<
              engine::FieldOrderingT<EnumA, TraitsA, FA>,
              engine::FieldOrderingT<EnumB, TraitsB, FB>> &&
          std::is_same_v<
              engine::FieldIndexingT<EnumA, TraitsA, FA>,
              engine::FieldIndexingT<EnumB, TraitsB, FB>> &&
          std::is_same_v<
              engine::FieldLayoutT<EnumA, TraitsA, FA>,
              engine::FieldLayoutT<EnumB, TraitsB, FB>>> {};

}  // namespace achilles::test_support
