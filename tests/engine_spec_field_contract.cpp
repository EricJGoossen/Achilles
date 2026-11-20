// Tests for include/engine/spec/field_contract.hpp.
#include <gtest/gtest.h>

#include <cstdint>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/vector3.hpp"
#include "engine/spec/field_contract.hpp"
#include "support/assembler_archetype.hpp"
#include "support/toy_field.hpp"

using achilles::engine::spec::FieldEnumLike;
using achilles::engine::spec::FieldHasAssembler;
using achilles::engine::spec::FieldTraitsLike;
using achilles::test_support::AssemblerArchetype;
using achilles::test_support::ToyField;
using achilles::test_support::ToyFieldTraits;

// Every check in this file is compile-time-only (a concept or a consteval
// function) -- there's no runtime behavior to exercise, so each TEST body
// is empty and the real assertions are the static_asserts above it. Kept
// as TESTs anyway (rather than bare file-scope static_asserts) so a
// failure names which specific check broke in the test-runner output, and
// so this file has runnable tests for gtest_discover_tests to find, per
// testing.md.

namespace {

enum class MissingKCount : std::uint8_t { kFoo, kBar };
static_assert(
    !FieldEnumLike<MissingKCount>,
    "An enum with no kCount enumerator at all must be rejected."
);

static_assert(FieldEnumLike<ToyField>);
static_assert(FieldEnumLike<achilles::algorithms::aba::ABAField>);

}  // namespace

namespace {

// Exactly what FieldEnumLike requires: a scoped enum ending in kCount.
enum class FieldEnumArchetype : std::uint8_t { kCount };
static_assert(FieldEnumLike<FieldEnumArchetype>);
static_assert(!FieldEnumLike<int>);

// One field, for the traits archetypes below.
enum class OneField : std::uint8_t { kField, kCount };

// Exactly what FieldHasAssembler requires of one field's traits: an
// AssemblerLike Assembler, and no more of one than AssemblerLike promises.
template <OneField F>
struct FieldHasAssemblerArchetype {
  using Assembler = AssemblerArchetype;
};
static_assert(FieldHasAssembler<
              OneField,
              FieldHasAssemblerArchetype,
              OneField::kField>);

// Exactly what FieldTraitsLike requires: the same, for every field.
template <OneField F>
struct FieldTraitsArchetype {
  using Assembler = AssemblerArchetype;
};
static_assert(FieldTraitsLike<OneField, FieldTraitsArchetype>);

}  // namespace

TEST(FieldEnumLikeConcept, AcceptsAndRejects) { SUCCEED(); }

namespace {

// Traits missing an Assembler for one field (here, ToyField::kVelocity)
// fails FieldHasAssembler for exactly that field -- and therefore fails
// FieldTraitsLike overall, since AllFieldsHaveAssemblers requires every
// field in [0, kCount) to have one.
template <ToyField F>
struct IncompleteTraits;
template <>
struct IncompleteTraits<ToyField::kPosition> {
  using Assembler = achilles::algorithms::Vector3Assembler<float>;
};
// No specialization for ToyField::kVelocity.

static_assert(FieldHasAssembler<ToyField, ToyFieldTraits, ToyField::kPosition>);
static_assert(FieldHasAssembler<ToyField, ToyFieldTraits, ToyField::kVelocity>);
static_assert(FieldHasAssembler<
              ToyField,
              IncompleteTraits,
              ToyField::kPosition>);
static_assert(
    !FieldHasAssembler<ToyField, IncompleteTraits, ToyField::kVelocity>,
    "A field with no Traits<F> specialization at all must fail "
    "FieldHasAssembler, not fail to compile."
);

}  // namespace

TEST(HasFieldAssemblerConcept, DetectsAMissingFieldSpecifically) { SUCCEED(); }

namespace {

// Traits where every field has *a* Traits<F>::Assembler member, but one
// of them isn't itself AssemblerLike (it's missing ScalarType/kNumFields/
// Read/Write entirely) -- FieldHasAssembler checks AssemblerLike<Assembler>
// too, not just that the typedef exists.
struct NotAnAssembler {};

template <ToyField F>
struct WrongAssemblerTypeTraits;
template <>
struct WrongAssemblerTypeTraits<ToyField::kPosition> {
  using Assembler = achilles::algorithms::Vector3Assembler<float>;
};
template <>
struct WrongAssemblerTypeTraits<ToyField::kVelocity> {
  using Assembler = NotAnAssembler;
};

static_assert(!FieldHasAssembler<
              ToyField,
              WrongAssemblerTypeTraits,
              ToyField::kVelocity>);
static_assert(!FieldTraitsLike<ToyField, WrongAssemblerTypeTraits>);
static_assert(!FieldTraitsLike<ToyField, IncompleteTraits>);

static_assert(FieldTraitsLike<ToyField, ToyFieldTraits>);
static_assert(FieldTraitsLike<
              achilles::algorithms::aba::ABAField,
              achilles::algorithms::aba::ABAFieldTraits>);

}  // namespace

TEST(FieldTraitsLikeConcept, RequiresEveryFieldToHaveARealAssembler) {
  SUCCEED();
}
