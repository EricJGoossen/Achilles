// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What an assembler, and the domain types it assembles, must provide.

#pragma once

#include <bit>
#include <concepts>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::assembly {

// Guarantees Target says what's safe to write into a lane no Op reads
// meaningfully -- a padding or sink row. Only the type knows: Vector3's zero
// is inert, but a zero Quaternion is degenerate, so its seed is Identity().
template <typename Target>
concept SeedableLike = requires {
  { Target::PaddingSeed() } -> std::same_as<Target>;
};

// Guarantees A's domain type has the shape A assembles: its ToTuple(), scalar
// and batched, returns exactly A::ExpectedTupleT, one element per child. A
// call check isn't enough: Write returns void, so its body -- where ToTuple()
// is read -- is never instantiated by one, and a malformed ToTuple() would
// fail only at the first real Write, maybe in another translation unit.
template <typename A>
concept AssemblableLike = requires(
    typename A::template Value<typename A::ScalarType> value,
    typename A::template Value<xsimd::batch<typename A::ScalarType>> batch_value
) {
  {
    value.ToTuple()
  }
  -> std::same_as<typename A::template ExpectedTupleT<typename A::ScalarType>>;
  {
    batch_value.ToTuple()
  } -> std::same_as<typename A::template ExpectedTupleT<
        xsimd::batch<typename A::ScalarType>>>;
};

// Guarantees T is something a field can be read or written as: an Assembler's
// ScalarType, a batch of it, or a LeafAssembler's whole record.
template <typename T>
concept FieldShapeLike = std::is_trivially_copyable_v<T>;

// The value A reads one instance as: what a View hands an Op for a plain,
// unbatched read.
template <typename A>
using AssembledT = typename A::template Value<typename A::ScalarType>;

// Guarantees what every field's Assembler declares, whatever memory it's read
// from: empty (View never instantiates one; a non-static data member would
// silently do nothing), a scalar type and a field count, the Value it reads
// one instance as, and the value a padding row holds. Enough for a field
// that's one whole trivially-copyable record (LeafAssembler<R>), which has
// no lanes to batch and no children to tuple up. Whether
// it actually reads and writes through a given Layout is
// AssemblerFitsLayoutLike, checked where a field pairs the two.
template <typename A>
concept AssemblerLike = std::is_empty_v<A> && requires {
  typename A::ScalarType;
  { A::kNumFields } -> std::convertible_to<size_t>;
  requires A::kNumFields > 0;
  typename AssembledT<A>;
  { A::PaddingSeed() } -> std::same_as<AssembledT<A>>;
};

// Detects whether A builds its value from children (an Assembler tree)
// rather than being a single leaf.
template <typename A>
concept DecomposesLike =
    requires { typename A::template ExpectedTupleT<typename A::ScalarType>; };

// Guarantees A's values can also be read lane-wide: AssemblerLike with
// a batched Value -- which only an arithmetic scalar has -- and, if it
// builds its value from children, a domain type that's AssemblableLike at
// both shapes (see there for why that shape check is what catches a
// malformed ToTuple() early). This is the surface a batched Op's View
// relies on.
template <typename A>
concept BatchAssemblerLike = AssemblerLike<A> && requires {
  typename A::template Value<xsimd::batch<typename A::ScalarType>>;
} && (!DecomposesLike<A> || AssemblableLike<A>);

// Guarantees A reads and writes one instance through Layout: Read gives back
// its Value, and Write takes it. The pairing a field binding makes (see
// spec::FieldBinding), and so where it's checked.
template <typename A, typename Layout>
concept AssemblerFitsLayoutLike =
    AssemblerLike<A> &&
    requires(const std::byte* read_ptr, std::byte* write_ptr, size_t stride) {
      {
        A::template Read<typename A::ScalarType, Layout>(read_ptr, stride)
      } -> std::same_as<AssembledT<A>>;
      {
        A::template Write<typename A::ScalarType, Layout>(
            write_ptr, stride, A::PaddingSeed()
        )
      } -> std::same_as<void>;
    };

}  // namespace achilles::engine::assembly
