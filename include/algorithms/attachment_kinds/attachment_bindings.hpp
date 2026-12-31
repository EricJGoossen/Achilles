// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// One piece of sim state an attachment reads: field F of hosted AlgorithmT, at
// the joint it's mounted on. F must be shared and ordered by joint, so the
// attachments name the same slot and read AlgorithmT's block, never a copy
// (AttachmentFieldTraits, attachment_data.hpp).
// Example: using ClockInput = SimInput<ClockAlgorithm, ClockField::kClock>;
template <engine::AlgorithmLike AlgorithmT, typename AlgorithmT::Enum F>
struct SimInput {
  using Source = AlgorithmT;
  using Enum = typename AlgorithmT::Enum;
  static constexpr Enum kField = F;
};

// The input a kind's declared input resolves to: a domain quantity's is given
// below, and a SimInput or OwnInput is its own.
// Example: BoundInputT<quantity::WorldTransform>
template <typename Input>
struct InputBinding;

// A SimInput binds to itself.
// Example: BoundInputT<SimInput<ClockAlgorithm, ClockField::kClock>>
template <engine::AlgorithmLike AlgorithmT, typename AlgorithmT::Enum F>
struct InputBinding<SimInput<AlgorithmT, F>> {
  using Type = SimInput<AlgorithmT, F>;
};

// A quantity the attachments keep as a field of their own
// (attachment_data.hpp), loaded from the .arow: data only an attachment reads,
// like how a body looks to a camera. kOwnFieldOf names its field. Example:
// using Type = OwnInput<quantity::VisualPose>;
template <typename Quantity>
struct OwnInput {
  using Value = typename Quantity::Value;
};

// An OwnInput binds to itself.
// Example: BoundInputT<OwnInput<quantity::VisualPose>>
template <typename Quantity>
struct InputBinding<OwnInput<Quantity>> {
  using Type = OwnInput<Quantity>;
};

// The input Input binds to (InputBinding).
template <typename Input>
using BoundInputT = typename InputBinding<Input>::Type;

// Whether a bound input is one of the attachments' own fields.
template <typename Input>
inline constexpr bool kIsOwnInput = false;
template <typename Quantity>
inline constexpr bool kIsOwnInput<OwnInput<Quantity>> = true;

namespace detail {

// A source field's traits and resolved policies (the specialization below).
// Example: detail::SourceTraitsOf<ABAAlgorithm, ABAField::kWorldTransform>
template <typename AlgorithmT, auto F>
struct SourceTraitsOf;

// Field F's traits and policies in Algorithm<EnumT, Traits>.
// Example: typename SourceTraitsOf<ABAAlgorithm, kField>::Ordering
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

// What a kind receives for one input: the source field's value at its own
// scalar (Transform<float> for ABA's kWorldTransform), or an own input's
// quantity's Value.
// Example: InputValueT<quantity::WorldTransform>
template <typename Input>
struct InputValueOf {
  using Type = engine::assembly::AssembledT<
      typename InputSource<Input>::Type::Assembler>;
};
// An own input's quantity's Value.
// Example: InputValueT<OwnInput<quantity::VisualPose>>
template <typename Quantity>
struct InputValueOf<OwnInput<Quantity>> {
  using Type = typename Quantity::Value;
};
// What a kind receives for Input (InputValueOf).
template <typename Input>
using InputValueT = typename InputValueOf<Input>::Type;

// ABA's kJointPosition.
// Example: BoundInputT<quantity::JointPosition>
template <>
struct InputBinding<quantity::JointPosition> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointPosition>;
};
// ABA's kJointVelocity.
// Example: BoundInputT<quantity::JointVelocity>
template <>
struct InputBinding<quantity::JointVelocity> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointVelocity>;
};
// ABA's kJointAcceleration.
// Example: BoundInputT<quantity::JointAcceleration>
template <>
struct InputBinding<quantity::JointAcceleration> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointAcceleration>;
};
// ABA's kJointSubspace.
// Example: BoundInputT<quantity::JointSubspace>
template <>
struct InputBinding<quantity::JointSubspace> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kJointSubspace>;
};
// ABA's kWorldTransform.
// Example: BoundInputT<quantity::WorldTransform>
template <>
struct InputBinding<quantity::WorldTransform> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kWorldTransform>;
};
// ABA's kSpatialVelocity.
// Example: BoundInputT<quantity::SpatialVelocity>
template <>
struct InputBinding<quantity::SpatialVelocity> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kSpatialVelocity>;
};
// ABA's kSpatialAcceleration.
// Example: BoundInputT<quantity::SpatialAcceleration>
template <>
struct InputBinding<quantity::SpatialAcceleration> {
  using Type = SimInput<aba::ABAAlgorithm, aba::ABAField::kSpatialAcceleration>;
};
// The broad phase's kCollisionPose.
// Example: BoundInputT<quantity::CollisionPose>
template <>
struct InputBinding<quantity::CollisionPose> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionPose>;
};
// The broad phase's kCollisionGroup.
// Example: BoundInputT<quantity::CollisionGroup>
template <>
struct InputBinding<quantity::CollisionGroup> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionGroup>;
};
// The broad phase's kCollisionExtents.
// Example: BoundInputT<quantity::CollisionExtents>
template <>
struct InputBinding<quantity::CollisionExtents> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionExtents>;
};
// The broad phase's kCollisionRadius.
// Example: BoundInputT<quantity::CollisionRadius>
template <>
struct InputBinding<quantity::CollisionRadius> {
  using Type = SimInput<
      broad_phase::BroadPhaseAlgorithm,
      broad_phase::BroadPhaseField::kCollisionRadius>;
};

// How a body looks: only cameras read it, so the attachments keep it.
// Example: BoundInputT<quantity::VisualPose>
template <>
struct InputBinding<quantity::VisualPose> {
  using Type = OwnInput<quantity::VisualPose>;
};
// An own field, as VisualPose is.
// Example: BoundInputT<quantity::VisualExtents>
template <>
struct InputBinding<quantity::VisualExtents> {
  using Type = OwnInput<quantity::VisualExtents>;
};
// An own field, as VisualPose is.
// Example: BoundInputT<quantity::VisualColor>
template <>
struct InputBinding<quantity::VisualColor> {
  using Type = OwnInput<quantity::VisualColor>;
};
// An own field, as VisualPose is.
// Example: BoundInputT<quantity::VisualShape>
template <>
struct InputBinding<quantity::VisualShape> {
  using Type = OwnInput<quantity::VisualShape>;
};

// Whether a quantity's Value is what reading its field gives.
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
static_assert(kValueOfItsField<quantity::CollisionGroup>);
static_assert(
    quantity::kCollisionGroupBits == kCollisionGroupCount,
    "quantity::CollisionGroup must hold every broad-phase collision group"
);

// Whether a truth sensor's quantity goes by its field's own name.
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
