// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Semi-implicit Euler: the velocity kick, then the position update, over
// ABA's own joint state.
#pragma once

#include <cstdint>
#include <string_view>

#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/spatial/dual.hpp"
#include "engine/algorithm.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/blocked_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::euler {

// Euler's fields, all ABA's own blocks.
enum class EulerField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,      // S
  kJointAcceleration,  // qdd
  // --- Mutated in place: integrator output, next step's kinematic input ---
  kJointVelocity,  // qd
  kJointPosition,  // q
  kCount
};
static_assert(engine::spec::FieldEnumLike<EulerField>);

// How each EulerField is stored (the specializations below). Every field is
// ABA's own block, shared through its slot, so the kick reads the qdd ABA just
// solved and the position update moves the q ABA reads next.
// Example: EulerFieldTraits<EulerField::kJointVelocity>::SharedAs
template <EulerField F>
struct EulerFieldTraits;

// S: ABA's kJointSubspace block (aba_data.hpp).
// Example: auto S = view.Field<EulerField::kJointSubspace>();
template <>
struct EulerFieldTraits<EulerField::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
  static constexpr std::string_view kName = "joint_subspace";
};

// qdd: ABA's kJointAcceleration block, so the qdd ABA solved reaches the kick.
// Example: auto qdd = view.Field<EulerField::kJointAcceleration>();
template <>
struct EulerFieldTraits<EulerField::kJointAcceleration> {
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};

// qd: the block ABA reads and the position update reads after the kick.
// Example: auto qd = view.Field<EulerField::kJointVelocity>();
template <>
struct EulerFieldTraits<EulerField::kJointVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};

// q: ABA's kJointPosition block, moved in place.
// Example: auto q = view.Field<EulerField::kJointPosition>();
template <>
struct EulerFieldTraits<EulerField::kJointPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
static_assert(engine::spec::FieldTraitsLike<EulerField, EulerFieldTraits>);

// Euler's View.
using EulerView = engine::view::ViewFactory<EulerField, EulerFieldTraits>;
static_assert(engine::spec::ViewLike<EulerView, EulerField>);

// Semi-implicit Euler, as hosted (registry.hpp).
using EulerAlgorithm = engine::Algorithm<EulerField, EulerFieldTraits>;
static_assert(engine::AlgorithmLike<EulerAlgorithm>);

}  // namespace achilles::algorithms::euler
