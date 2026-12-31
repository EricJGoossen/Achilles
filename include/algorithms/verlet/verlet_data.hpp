// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Velocity Verlet: its fields, their traits and its view.

#pragma once

#include <cstdint>
#include <string_view>

#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/matrix.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/transform.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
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

namespace achilles::algorithms::verlet {

// Velocity Verlet's fields: no state of its own, every one ABA's block
// (aba_data.hpp), so its kicks read the qdd ABA solved and its drift moves the
// q ABA reads next.
enum class VerletField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,      // S
  kJointAcceleration,  // qdd

  // --- Mutated in place: integrator output, next ABA evaluation's input ---
  kJointVelocity,  // qd
  kJointPosition,  // q

  kCount
};
static_assert(engine::spec::FieldEnumLike<VerletField>);

// How each VerletField is stored (the specializations below).
// Example: VerletFieldTraits<VerletField::kJointVelocity>::SharedAs
template <VerletField F>
struct VerletFieldTraits;

// S: ABA's kJointSubspace block.
// Example: auto S = view.Field<VerletField::kJointSubspace>();
template <>
struct VerletFieldTraits<VerletField::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
  static constexpr std::string_view kName = "joint_subspace";
};
// qdd: ABA's kJointAcceleration block.
// Example: auto qdd = view.Field<VerletField::kJointAcceleration>();
template <>
struct VerletFieldTraits<VerletField::kJointAcceleration> {
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};
// qd: ABA's kJointVelocity block, kicked in place.
// Example: auto qd = view.Field<VerletField::kJointVelocity>();
template <>
struct VerletFieldTraits<VerletField::kJointVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};
// q: ABA's kJointPosition block, drifted in place.
// Example: auto q = view.Field<VerletField::kJointPosition>();
template <>
struct VerletFieldTraits<VerletField::kJointPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
static_assert(engine::spec::FieldTraitsLike<VerletField, VerletFieldTraits>);

// Velocity Verlet's View.
using VerletView = engine::view::ViewFactory<VerletField, VerletFieldTraits>;
static_assert(engine::spec::ViewLike<VerletView, VerletField>);

// The topology Verlet's rows follow.
using VerletTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<VerletTopology>);

// Velocity Verlet, as hosted (registry.hpp).
using VerletAlgorithm = engine::Algorithm<VerletField, VerletFieldTraits>;
static_assert(engine::AlgorithmLike<VerletAlgorithm>);

}  // namespace achilles::algorithms::verlet
