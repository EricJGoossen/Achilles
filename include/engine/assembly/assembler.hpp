// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Converts domain types to and from flat scalar leaves.
// Doc: docs/code/engine_assembly_assembler.md

#pragma once

#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "engine/assembly/assembler_contract.hpp"
#include "engine/assembly/leaf_assembler.hpp"
#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::assembly {

// Marks N consecutive children in an Assembler's Children: N copies of the
// enclosing Assembler's own T, or of ChildType when given.
// Example: Assembler<Inertia, T, T, Vector3Assembler<T>, RepeatTypes<6>>
template <size_t N, typename ChildType = void>
struct RepeatTypes {};

// Marks a child Assembler template, instantiated with its immediately
// enclosing Assembler's own T rather than given one at the use site.
// Example: Assembler<Transform, T, Templated<Vector3Assembler>, ...>
template <template <typename> class TT>
struct Templated {};

namespace detail {

using util::Concat;
using util::ConcatT;
using util::RepeatList;
using util::RepeatListT;
using util::TypeList;

// -- Flattening (expands RepeatTypes in place) --

// A child as an assembler: a nested Assembler is itself, so after flattening
// every child is handled alike.
// Example: typename ChildAssembler<float>::Type  // LeafAssembler<float>
template <typename Child>
struct ChildAssembler {
  using Type = Child;
};
// An arithmetic child is its LeafAssembler.
template <typename Child>
  requires std::is_arithmetic_v<Child>
struct ChildAssembler<Child> {
  using Type = LeafAssembler<Child>;
};

// One child, flattened into a list of assemblers. ResolveT is the enclosing
// Assembler's T, which a bare RepeatTypes<N> repeats; ordinary children ignore
// it.
// Example: typename FlattenOne<float, Child>::Type
template <typename ResolveT, typename Child>
struct FlattenOne {
  using Type = TypeList<typename ChildAssembler<Child>::Type>;
};

// A Templated child, instantiated at the enclosing T.
template <typename ResolveT, template <typename> class TT>
struct FlattenOne<ResolveT, Templated<TT>> {
  using Type = typename FlattenOne<ResolveT, TT<ResolveT>>::Type;
};

// A RepeatTypes child, expanded into N copies.
template <typename ResolveT, size_t N, typename ChildType>
struct FlattenOne<ResolveT, RepeatTypes<N, ChildType>> {
  using ElemType =
      std::conditional_t<std::is_void_v<ChildType>, ResolveT, ChildType>;
  using Type = RepeatListT<typename FlattenOne<ResolveT, ElemType>::Type, N>;
};

// Every child, flattened and concatenated in order.
// Example: FlattenPackT<T, Children...>
template <typename ResolveT, typename... Ts>
struct FlattenPack {
  using Type = ConcatT<typename FlattenOne<ResolveT, Ts>::Type...>;
};

// Every child, flattened (FlattenPack).
template <typename ResolveT, typename... Ts>
using FlattenPackT = typename FlattenPack<ResolveT, Ts...>::Type;

using util::ToTuple;
using util::ToTupleT;

// -- Scalar/offset helpers (operate on the flattened list, every element
// an assembler) --

// A flattened child's Value at TargetScalar: one element of ExpectedTupleT.
template <typename TargetScalar, typename Child>
using ExpectedElemT = typename Child::template Value<TargetScalar>;

// Which leaf a child's first leaf is: the leaves of every child before it.
// Example: detail::FieldOffset<ChildTuple, 2>::kValue
template <typename Tuple, size_t Index>
struct FieldOffset {
  static constexpr size_t kValue =
      FieldOffset<Tuple, Index - 1>::kValue +
      std::tuple_element_t<Index - 1, Tuple>::kNumFields;
};

// The first child starts at leaf 0.
template <typename Tuple>
struct FieldOffset<Tuple, 0> {
  static constexpr size_t kValue = 0;
};

// The leaves of every child together: an Assembler's kNumFields.
//
// Tuple: the flattened children.
// Is: 0 .. children - 1.
// Returns: the total leaves.
// Example: SumFields<ChildTuple>(ChildIndices{})
template <typename Tuple, size_t... Is>
constexpr size_t SumFields(std::index_sequence<Is...>) {
  return (std::tuple_element_t<Is, Tuple>::kNumFields + ...);
}

// Whether every child's scalar is T, as an Assembler tree requires.
//
// T: the tree's scalar.
// Tuple: the flattened children.
// Is: 0 .. children - 1.
// Returns: whether they all match.
// Example: static_assert(AllMatchScalar<T, ChildTuple>(ChildIndices{}));
template <typename T, typename Tuple, size_t... Is>
constexpr bool AllMatchScalar(std::index_sequence<Is...>) {
  return (
      std::is_same_v<T, typename std::tuple_element_t<Is, Tuple>::ScalarType> &&
      ...
  );
}

}  // namespace detail

// Converts a domain type Target<T> to and from its flat scalar leaves: its
// Children, in Target's own ToTuple() order, each a leaf or a nested
// Assembler. It only knows which leaves Target has; the Layout says where each
// sits and how to load it, all at compile time. Reads at T, or at a batch of T
// gathering several rows' lanes at once.
// Example: using Vector3Assembler = Assembler<math::Vector3, T, T, T, T>;
template <template <typename> class Target, typename T, typename... Children>
class Assembler {
  // Its children, flattened, each an assembler.
  using ChildTuple = detail::ToTupleT<detail::FlattenPackT<T, Children...>>;

  static constexpr size_t kNumChildren =
      std::tuple_size_v<ChildTuple>;  // flattened
  static_assert(kNumChildren > 0, "Assembler needs at least one child.");

  using ChildIndices = std::make_index_sequence<kNumChildren>;

 public:
  using ScalarType = T;

  // How many scalar leaves a Target flattens to.
  static constexpr size_t kNumFields =
      detail::SumFields<ChildTuple>(ChildIndices{});

  // What Read, Broadcast and Zero produce: Target at TargetScalar, the scalar
  // or a batch of it -- two reads of the same storage. Declared, so a View
  // names it without instantiating Read.
  template <typename TargetScalar>
    requires(std::same_as<TargetScalar, T> ||
             std::same_as<TargetScalar, xsimd::batch<T>>)
  using Value = Target<TargetScalar>;

  // Reads one instance, or a batch of consecutive ones, leaf by leaf through
  // Layout.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // field0: the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // Returns: the value.
  // Example: auto v = Vector3Assembler<float>::Read<Batch, PlanarLayout>(p, s);
  template <typename TargetScalar, typename Layout>
  static Value<TargetScalar> Read(
      const std::byte* field0, size_t field_stride_bytes
  ) {
    return ReadImpl<TargetScalar, Layout, false>(
        field0, field_stride_bytes, ChildIndices{}
    );
  }

  // Read's broadcasting counterpart: the one instance at field0, in every lane
  // -- what a View hands an Op reading through a BroadcastIndex. The same type
  // as Read's, so an Op never sees the difference.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // field0: the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // Returns: the value, broadcast.
  // Example: auto g = Vector3Assembler<float>::Broadcast<Batch, Planar>(p, s);
  template <typename TargetScalar, typename Layout>
  static Value<TargetScalar> Broadcast(
      const std::byte* field0, size_t field_stride_bytes
  ) {
    return ReadImpl<TargetScalar, Layout, true>(
        field0, field_stride_bytes, ChildIndices{}
    );
  }

  // Writes one instance, or a batch, leaf by leaf through Layout.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // ValueT: the value, with ToTuple() matching ExpectedTupleT.
  // field0: (out) the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // value: the value.
  // Example: Vector3Assembler<float>::Write<Batch, PlanarLayout>(p, s, v);
  template <typename TargetScalar, typename Layout, typename ValueT>
  static void Write(
      std::byte* field0, size_t field_stride_bytes, const ValueT& value
  ) {
    static_assert(
        std::is_same_v<TargetScalar, ScalarType> ||
            std::is_same_v<TargetScalar, xsimd::batch<ScalarType>>,
        "Write<TargetScalar> requires TargetScalar to be this "
        "Assembler's ScalarType or an xsimd::batch of it."
    );
    WriteImpl<TargetScalar, Layout>(
        field0, field_stride_bytes, value.ToTuple(), ChildIndices{}
    );
  }

  // Every leaf zero: what an accumulating output starts from, so an Op adding
  // onto it adds onto nothing.
  //
  // TargetScalar: T, or a batch of T.
  // Returns: the zero value.
  // Example: auto sum = Vector3Assembler<float>::Zero<Batch>();
  template <typename TargetScalar>
  static Value<TargetScalar> Zero() {
    return ZeroImpl<TargetScalar>(ChildIndices{});
  }

  // Write's reducing counterpart: adds the sum of the lanes of `value` named
  // in `lanes` into the one instance at field0, leaf by leaf -- what a View
  // does with an output stored through a BroadcastIndex.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // ValueT: the value, with ToTuple() matching ExpectedTupleT.
  // field0: (out) the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // value: what's added.
  // lanes: which lanes are summed, bit i for lane i.
  // Example: Vector3Assembler<float>::Accumulate<Batch, PlanarLayout>(p, s, v);
  template <typename TargetScalar, typename Layout, typename ValueT>
  static void Accumulate(
      std::byte* field0,
      size_t field_stride_bytes,
      const ValueT& value,
      std::uint64_t lanes = ~std::uint64_t{0}
  ) {
    static_assert(
        std::is_same_v<TargetScalar, ScalarType> ||
            std::is_same_v<TargetScalar, xsimd::batch<ScalarType>>,
        "Accumulate<TargetScalar> requires TargetScalar to be this "
        "Assembler's ScalarType or an xsimd::batch of it."
    );
    AccumulateImpl<TargetScalar, Layout>(
        field0, field_stride_bytes, value.ToTuple(), lanes, ChildIndices{}
    );
  }

  // What a padding row holds: Target's own PaddingSeed, since only the type
  // knows what's inert for it (SeedableLike).
  //
  // Returns: the seed.
  // Example: A::Write<T, Layout>(row, stride, A::PaddingSeed());
  static Target<ScalarType> PaddingSeed()
    requires SeedableLike<Target<ScalarType>>
  {
    return Target<ScalarType>::PaddingSeed();
  }

 private:
  // Declared, never defined: named only inside decltype() for ExpectedTupleT,
  // which must come after it, since an alias isn't a complete-class context.
  //
  // TargetScalar: T, or a batch of T.
  // Is: 0 .. children - 1.
  // Returns: the tuple type.
  // Example: decltype(ExpectedTupleTypeImpl<T>(ChildIndices{}))
  template <typename TargetScalar, size_t... Is>
  static auto ExpectedTupleTypeImpl(std::index_sequence<Is...>)
      -> std::tuple<detail::ExpectedElemT<
          TargetScalar,
          std::tuple_element_t<Is, ChildTuple>>...>;

 public:
  // The exact tuple type Write needs value.ToTuple() to return: one element per
  // child, each that child's Value at TargetScalar. AssemblableLike checks a
  // domain type's real ToTuple() against it.
  template <typename TargetScalar>
  using ExpectedTupleT =
      decltype(ExpectedTupleTypeImpl<TargetScalar>(ChildIndices{}));

 private:
  static_assert(
      detail::AllMatchScalar<T, ChildTuple>(ChildIndices{}),
      "All leaves in an Assembler tree must match its scalar type T."
  );

  // Which leaf child Index starts at.
  //
  // Index: the child.
  // Returns: its first leaf.
  // Example: Layout::LeafAt(field0, FieldOffset<2>(), stride)
  template <size_t Index>
  static constexpr size_t FieldOffset() {
    return detail::FieldOffset<ChildTuple, Index>::kValue;
  }

  // A child's gather read.
  //
  // Child: the child's assembler.
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // Splat: false.
  // field0: the child's first leaf.
  // field_stride_bytes: the distance between leaves.
  // Returns: the child's value.
  // Example: ReadChild<Child, T, Layout, false>(leaf, stride)
  template <typename Child, typename TargetScalar, typename Layout, bool Splat>
    requires(!Splat)
  static auto ReadChild(const std::byte* field0, size_t field_stride_bytes) {
    return Child::template Read<TargetScalar, Layout>(
        field0, field_stride_bytes
    );
  }
  // A child's broadcast read.
  //
  // Child: the child's assembler.
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // Splat: true.
  // field0: the child's first leaf.
  // field_stride_bytes: the distance between leaves.
  // Returns: the child's value, broadcast.
  // Example: ReadChild<Child, T, Layout, true>(leaf, stride)
  template <typename Child, typename TargetScalar, typename Layout, bool Splat>
    requires(Splat)
  static auto ReadChild(const std::byte* field0, size_t field_stride_bytes) {
    return Child::template Broadcast<TargetScalar, Layout>(
        field0, field_stride_bytes
    );
  }

  // A Target with its own Zero() builds it that way: a type whose
  // constructor validates its parts (Inertia's physical-validity assert)
  // rejects all-zero parts, but its own Zero() is exactly every leaf zero,
  // built without that check. Anything else is built from zero children.
  template <typename TargetScalar, size_t... Is>
    requires requires { Target<TargetScalar>::Zero(); }
  // A Target with its own Zero() is built by it: a type whose constructor
  // validates its parts (Inertia) would reject all-zero parts.
  //
  // TargetScalar: T, or a batch of T.
  // Is: 0 .. children - 1.
  // Returns: Target::Zero().
  // Example: ZeroImpl<T>(ChildIndices{})
  static Target<TargetScalar> ZeroImpl(std::index_sequence<Is...>) {
    return Target<TargetScalar>::Zero();
  }
  // Any other Target is built from zero children.
  //
  // TargetScalar: T, or a batch of T.
  // Is: 0 .. children - 1.
  // Returns: the zero value.
  // Example: ZeroImpl<T>(ChildIndices{})
  template <typename TargetScalar, size_t... Is>
  static Target<TargetScalar> ZeroImpl(std::index_sequence<Is...>) {
    return Target<TargetScalar>(
        std::tuple_element_t<Is, ChildTuple>::template Zero<TargetScalar>()...
    );
  }

  // Accumulates each child's part into its own leaves.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // Tuple: the value's ToTuple().
  // Is: 0 .. children - 1.
  // field0: (out) the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // parts: the value's parts.
  // lanes: which lanes are summed.
  // Example: AccumulateImpl<T, Layout>(p, s, parts, lanes, ChildIndices{});
  template <
      typename TargetScalar,
      typename Layout,
      typename Tuple,
      size_t... Is>
  static void
  AccumulateImpl(std::byte* field0, size_t field_stride_bytes, const Tuple& parts, std::uint64_t lanes, std::index_sequence<Is...>) {
    (std::tuple_element_t<Is, ChildTuple>::
         template Accumulate<TargetScalar, Layout>(
             Layout::LeafAt(field0, FieldOffset<Is>(), field_stride_bytes),
             field_stride_bytes,
             std::get<Is>(parts),
             lanes
         ),
     ...);
  }

  // Builds Target from each child's read, gathered or splat.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // Splat: whether to broadcast.
  // Is: 0 .. children - 1.
  // field0: the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // Returns: the value.
  // Example: ReadImpl<T, Layout, false>(p, s, ChildIndices{})
  template <typename TargetScalar, typename Layout, bool Splat, size_t... Is>
  static Target<TargetScalar>
  ReadImpl(const std::byte* field0, size_t field_stride_bytes, std::index_sequence<Is...>) {
    return Target<TargetScalar>(ReadChild<
                                std::tuple_element_t<Is, ChildTuple>,
                                TargetScalar,
                                Layout,
                                Splat>(
        Layout::LeafAt(field0, FieldOffset<Is>(), field_stride_bytes),
        field_stride_bytes
    )...);
  }

  // Writes each child's part into its own leaves.
  //
  // TargetScalar: T, or a batch of T.
  // Layout: the field's layout.
  // Tuple: the value's ToTuple().
  // Is: 0 .. children - 1.
  // field0: (out) the instance's address in leaf 0.
  // field_stride_bytes: the distance between leaves.
  // parts: the value's parts.
  // Example: WriteImpl<T, Layout>(p, s, value.ToTuple(), ChildIndices{});
  template <
      typename TargetScalar,
      typename Layout,
      typename Tuple,
      size_t... Is>
  static void
  WriteImpl(std::byte* field0, size_t field_stride_bytes, const Tuple& parts, std::index_sequence<Is...>) {
    (std::tuple_element_t<Is, ChildTuple>::template Write<TargetScalar, Layout>(
         Layout::LeafAt(field0, FieldOffset<Is>(), field_stride_bytes),
         field_stride_bytes,
         std::get<Is>(parts)
     ),
     ...);
  }
};

}  // namespace achilles::engine::assembly
