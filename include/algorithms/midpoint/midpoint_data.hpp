// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implicit midpoint: its fields, their traits and its view.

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

namespace achilles::algorithms::midpoint {

// Implicit midpoint's fields: four ABA blocks and its own per-tick scratch.
enum class MidpointField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,      // S
  kJointAcceleration,  // qdd (ABA's result at the current midpoint trial)

  // --- Mutated in place: the midpoint trial ABA is evaluated at, then the
  // committed (q_{n+1}, qd_{n+1}) ---
  kJointPosition,  // q
  kJointVelocity,  // qd

  // --- Per-tick scratch, private to this algorithm ---
  kStartPosition,  // q_n
  kStartVelocity,  // qd_n
  kNextVelocity,   // qd_{n+1}, the current fixed-point estimate

  kCount
};
static_assert(engine::spec::FieldEnumLike<MidpointField>);

// How each MidpointField is stored (the specializations below). The first four
// are ABA's own blocks (aba_data.hpp), so every trial written into q and qd is
// what ABA reads next. The scratch fields are private and unnamed: never
// loaded, meaningless between ticks.
// Example: MidpointFieldTraits<MidpointField::kNextVelocity>::Ordering
template <MidpointField F>
struct MidpointFieldTraits;

// S: ABA's kJointSubspace block.
// Example: auto S = view.Field<MidpointField::kJointSubspace>();
template <>
struct MidpointFieldTraits<MidpointField::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
  static constexpr std::string_view kName = "joint_subspace";
};
// qdd: ABA's kJointAcceleration block.
// Example: auto qdd = view.Field<MidpointField::kJointAcceleration>();
template <>
struct MidpointFieldTraits<MidpointField::kJointAcceleration> {
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};
// q: ABA's kJointPosition block.
// Example: auto q = view.Field<MidpointField::kJointPosition>();
template <>
struct MidpointFieldTraits<MidpointField::kJointPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
// qd: ABA's kJointVelocity block.
// Example: auto qd = view.Field<MidpointField::kJointVelocity>();
template <>
struct MidpointFieldTraits<MidpointField::kJointVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};
// q_n, private scratch.
// Example: auto q_start = view.Field<MidpointField::kStartPosition>();
template <>
struct MidpointFieldTraits<MidpointField::kStartPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// qd_n, private scratch.
// Example: auto qd_start = view.Field<MidpointField::kStartVelocity>();
template <>
struct MidpointFieldTraits<MidpointField::kStartVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// The estimate of qd_{n+1}, private scratch.
// Example: auto qd_next = view.Field<MidpointField::kNextVelocity>();
template <>
struct MidpointFieldTraits<MidpointField::kNextVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
static_assert(engine::spec::
                  FieldTraitsLike<MidpointField, MidpointFieldTraits>);

// Implicit midpoint's View.
using MidpointView =
    engine::view::ViewFactory<MidpointField, MidpointFieldTraits>;
static_assert(engine::spec::ViewLike<MidpointView, MidpointField>);

// The topology implicit midpoint's rows follow.
using MidpointTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<MidpointTopology>);

// Implicit midpoint, as hosted (registry.hpp).
using MidpointAlgorithm = engine::Algorithm<MidpointField, MidpointFieldTraits>;
static_assert(engine::AlgorithmLike<MidpointAlgorithm>);

}  // namespace achilles::algorithms::midpoint
