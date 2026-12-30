// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetypes for engine/assembly/assembler_contract.hpp, each
// checked against its concept, and the real assemblers that must keep
// satisfying them. Compile-time only: every check is a static_assert.
#include <concepts>
#include <cstddef>
#include <tuple>
#include <xsimd/xsimd.hpp>

#include "algorithms/sim_types.hpp"
#include "engine/assembly/assembler_contract.hpp"
#include "policy/layout/planar_layout.hpp"
#include "support/assembler_archetype.hpp"

using achilles::algorithms::Vector3Assembler;
using achilles::engine::assembly::AssemblableLike;
using achilles::engine::assembly::AssemblerFitsLayoutLike;
using achilles::engine::assembly::AssemblerLike;
using achilles::engine::assembly::BatchAssemblerLike;
using achilles::engine::assembly::DecomposesLike;
using achilles::engine::assembly::FieldShapeLike;
using achilles::engine::assembly::SeedableLike;
using achilles::policy::layout::PlanarLayout;
using achilles::test_support::AssemblerArchetype;

namespace {

// Exactly what SeedableLike requires. Nothing else.
struct SeedableArchetype {
  static SeedableArchetype PaddingSeed() { return {}; }
};
static_assert(SeedableLike<SeedableArchetype>);
static_assert(!SeedableLike<int>);

// One value of one child, at any scalar: what AssemblableArchetype's Value
// is, so its ToTuple() has exactly the ExpectedTupleT shape.
template <typename T>
struct OneChild {
  T child;
  std::tuple<T> ToTuple() const { return {child}; }
};

// Exactly what AssemblableLike requires. Nothing else.
struct AssemblableArchetype {
  using ScalarType = float;
  template <typename T>
  using Value = OneChild<T>;
  template <typename T>
  using ExpectedTupleT = std::tuple<T>;
};
static_assert(AssemblableLike<AssemblableArchetype>);

// A ToTuple() of the wrong arity is exactly what AssemblableLike catches.
struct WrongArityAssemblable {
  using ScalarType = float;
  template <typename T>
  using Value = OneChild<T>;
  template <typename T>
  using ExpectedTupleT = std::tuple<T, T>;
};
static_assert(!AssemblableLike<WrongArityAssemblable>);

// Exactly what FieldShapeLike requires: a trivially copyable record.
struct FieldShapeArchetype {
  float value;
};
static_assert(FieldShapeLike<FieldShapeArchetype>);

// AssemblerArchetype (support/assembler_archetype.hpp) checks itself; a
// non-empty type isn't one.
static_assert(AssemblerLike<AssemblerArchetype>);
struct WithAMember {
  using ScalarType = float;
  static constexpr std::size_t kNumFields = 1;
  template <typename T>
  using Value = T;
  static float PaddingSeed() { return 0.0F; }
  int member;
};
static_assert(!AssemblerLike<WithAMember>);

// Exactly what DecomposesLike requires. Nothing else.
struct DecomposesArchetype {
  using ScalarType = float;
  template <typename T>
  using ExpectedTupleT = std::tuple<T>;
};
static_assert(DecomposesLike<DecomposesArchetype>);
static_assert(!DecomposesLike<AssemblerArchetype>);

// Exactly what BatchAssemblerLike requires: AssemblerLike with a Value at a
// batch too, and no children.
struct BatchAssemblerArchetype {
  using ScalarType = float;
  static constexpr std::size_t kNumFields = 1;
  template <typename T>
    requires std::same_as<T, float> || std::same_as<T, xsimd::batch<float>>
  using Value = T;
  static float PaddingSeed() { return 0.0F; }
};
static_assert(BatchAssemblerLike<BatchAssemblerArchetype>);
static_assert(BatchAssemblerLike<Vector3Assembler<float>>);

// Exactly what AssemblerFitsLayoutLike requires: AssemblerLike, with a Read
// and a Write through any layout.
struct AssemblerFitsLayoutArchetype {
  using ScalarType = float;
  static constexpr std::size_t kNumFields = 1;
  template <std::same_as<float> T>
  using Value = T;
  static float PaddingSeed() { return 0.0F; }
  template <typename T, typename Layout>
  static float Read(const std::byte* /*ptr*/, std::size_t /*stride*/) {
    return 0.0F;
  }
  template <typename T, typename Layout>
  static void Write(std::byte* /*ptr*/, std::size_t /*stride*/, float /*v*/) {}
};
static_assert(AssemblerFitsLayoutLike<
              AssemblerFitsLayoutArchetype,
              PlanarLayout>);
static_assert(!AssemblerFitsLayoutLike<AssemblerArchetype, PlanarLayout>);
static_assert(AssemblerFitsLayoutLike<Vector3Assembler<float>, PlanarLayout>);

}  // namespace
