// Binds each sim quantity to the field that holds it.
// Doc: docs/code/algorithms_attachment_kinds_attachment_bindings.md

#pragma once

#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "engine/algorithm.hpp"
#include "engine/assembly/assembler.hpp"
#include "engine/binding.hpp"
#include "engine/spec/step_contract.hpp"

// What names sim data for an attachment: a field of a hosted Algorithm, and
// which field holds each quantity a kind can ask for
// (domain/attachment/sim_quantities.hpp) -- the one place an attachment's data
// meets the algorithm that computes it.
namespace achilles::algorithms::attachment_kinds {

namespace quantity = domain::attachment::quantity;

// One piece of sim state an attachment reads: field F of the hosted Algorithm
// AlgorithmT, at the joint it's mounted on. F must be shared
// (Traits<F>::SharedAs) and ordered by joint (TopologicalOrdering): the
// attachment algorithm names that same slot to read the exact block AlgorithmT
// keeps, never a copy (see AttachmentFieldTraits, attachment_data.hpp).
template <engine::AlgorithmLike AlgorithmT, typename AlgorithmT::Enum F>
struct SimInput {
  using Source = AlgorithmT;
  using Enum = typename AlgorithmT::Enum;
  static constexpr Enum kField = F;
};

// The SimInput a kind's declared input resolves to: a domain quantity's is
// given below, and a SimInput is its own.
template <typename Input>
struct InputBinding;

template <engine::AlgorithmLike AlgorithmT, typename AlgorithmT::Enum F>
struct InputBinding<SimInput<AlgorithmT, F>> {
  using Type = SimInput<AlgorithmT, F>;
};

// A quantity the attachment algorithm keeps itself, as a field of its own
// (AttachmentField, attachment_data.hpp) loaded from the .arow, rather than
// reading another algorithm's: data nothing but an attachment reads, like how
// a body looks to a camera. Its field is named by kOwnFieldOf there.
template <typename Quantity>
struct OwnInput {
  using Value = typename Quantity::Value;
};

template <typename Quantity>
struct InputBinding<OwnInput<Quantity>> {
  using Type = OwnInput<Quantity>;
};

template <typename Input>
using BoundInputT = typename InputBinding<Input>::Type;

// Whether a bound input is one of the attachment algorithm's own fields.
template <typename Input>
inline constexpr bool kIsOwnInput = false;
template <typename Quantity>
inline constexpr bool kIsOwnInput<OwnInput<Quantity>> = true;

namespace detail {

template <typename AlgorithmT, auto F>
struct SourceTraitsOf;

template <
    engine::spec::FieldEnumLike EnumT,
    template <EnumT>
    class Traits,
    EnumT F>
struct SourceTraitsOf<engine::Algorithm<EnumT, Traits>, F> {
  using Type = Traits<F>;
  static constexpr bool kShared = engine::FieldHasSlot<EnumT, Traits, F>;
  using Ordering = engine::FieldOrderingT<EnumT, Traits, F>;
  using Layout = engine::FieldLayoutT<EnumT, Traits, F>;
  using Indexing = engine::FieldIndexingT<EnumT, Traits, F>;
  using Buffering = engine::FieldBufferingT<EnumT, Traits, F>;
};

}  // namespace detail

// The Traits<F> an input's source field was declared with, and the policies
// it resolves to.
template <typename Input>
using InputSource = detail::SourceTraitsOf<
    typename BoundInputT<Input>::Source,
    BoundInputT<Input>::kField>;

// What a kind receives for one input: the source field's value read at its
// own scalar -- e.g. Transform<float> for ABA's kWorldTransform -- or, for an
// own input, its quantity's Value (which its field is checked to give).
template <typename Input>
struct InputValueOf {
  using Type = engine::assembly::AssembledT<
      typename InputSource<Input>::Type::Assembler>;
};
template <typename Quantity>
struct InputValueOf<OwnInput<Quantity>> {
  using Type = typename Quantity::Value;
};
template <typename Input>
using InputValueT = typename InputValueOf<Input>::Type;

template <>
struct InputBinding<quantity::JointPosition> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointPosition>;
};
template <>
struct InputBinding<quantity::JointVelocity> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointVelocity>;
};
template <>
struct InputBinding<quantity::JointAcceleration> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointAcceleration>;
};
template <>
struct InputBinding<quantity::JointSubspace> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointSubspace>;
};
template <>
struct InputBinding<quantity::WorldTransform> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kWorldTransform>;
};
template <>
struct InputBinding<quantity::SpatialVelocity> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kSpatialVelocity>;
};
template <>
struct InputBinding<quantity::SpatialAcceleration> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kSpatialAcceleration>;
};
template <>
struct InputBinding<quantity::CollisionPose> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionPose>;
};
template <>
struct InputBinding<quantity::CollisionExtents> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionExtents>;
};
template <>
struct InputBinding<quantity::CollisionRadius> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionRadius>;
};

// How a body looks: only cameras read it, so the attachment algorithm keeps it.
template <>
struct InputBinding<quantity::VisualPose> {
  using Type = OwnInput<quantity::VisualPose>;
};
template <>
struct InputBinding<quantity::VisualExtents> {
  using Type = OwnInput<quantity::VisualExtents>;
};
template <>
struct InputBinding<quantity::VisualColor> {
  using Type = OwnInput<quantity::VisualColor>;
};
template <>
struct InputBinding<quantity::VisualShape> {
  using Type = OwnInput<quantity::VisualShape>;
};

// A quantity's Value is what reading its field gives.
template <typename Quantity>
inline constexpr bool kValueOfItsField =
    std::is_same_v<typename Quantity::Value, InputValueT<Quantity>>;
static_assert(kValueOfItsField<quantity::JointPosition>);
static_assert(kValueOfItsField<quantity::JointVelocity>);
static_assert(kValueOfItsField<quantity::JointAcceleration>);
static_assert(kValueOfItsField<quantity::JointSubspace>);
static_assert(kValueOfItsField<quantity::WorldTransform>);
static_assert(kValueOfItsField<quantity::SpatialVelocity>);
static_assert(kValueOfItsField<quantity::SpatialAcceleration>);
static_assert(kValueOfItsField<quantity::CollisionPose>);
static_assert(kValueOfItsField<quantity::CollisionExtents>);
static_assert(kValueOfItsField<quantity::CollisionRadius>);

// A quantity named for a truth sensor goes by its field's own name.
template <typename Quantity>
inline constexpr bool kNamedAsItsField =
    InputSource<Quantity>::Type::kName == Quantity::kName;
static_assert(kNamedAsItsField<quantity::JointPosition>);
static_assert(kNamedAsItsField<quantity::JointVelocity>);
static_assert(kNamedAsItsField<quantity::JointAcceleration>);
static_assert(kNamedAsItsField<quantity::WorldTransform>);
static_assert(kNamedAsItsField<quantity::SpatialVelocity>);
static_assert(kNamedAsItsField<quantity::SpatialAcceleration>);

}  // namespace achilles::algorithms::attachment_kinds
