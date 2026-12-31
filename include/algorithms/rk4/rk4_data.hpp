// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Runge-Kutta 4: its fields, their traits and its view.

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

namespace achilles::algorithms::rk4 {

// RK4's fields: four ABA blocks and its own per-tick scratch.
enum class RK4Field : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,      // S
  kJointAcceleration,  // qdd (ABA's result at the current stage, k_a)

  // --- Mutated in place: each stage's state (k_v is the stage's qd), then
  // the committed (q_{n+1}, qd_{n+1}) ---
  kJointPosition,  // q
  kJointVelocity,  // qd

  // --- Per-tick scratch, private to this algorithm ---
  kStartPosition,    // q_n
  kStartVelocity,    // qd_n
  kVelocitySum,      // k_v1 + 2 k_v2 + 2 k_v3 + k_v4, accumulated per stage
  kAccelerationSum,  // k_a1 + 2 k_a2 + 2 k_a3 + k_a4, accumulated per stage

  kCount
};
static_assert(engine::spec::FieldEnumLike<RK4Field>);

// How each RK4Field is stored (the specializations below). The first four are
// ABA's own blocks (aba_data.hpp), so every stage state written into q and qd
// is what ABA reads next. The scratch fields are private and unnamed: never
// loaded, meaningless between ticks.
// Example: RK4FieldTraits<RK4Field::kVelocitySum>::Ordering
template <RK4Field F>
struct RK4FieldTraits;

// S: ABA's kJointSubspace block.
// Example: auto S = view.Field<RK4Field::kJointSubspace>();
template <>
struct RK4FieldTraits<RK4Field::kJointSubspace> {
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::BlockedLayout;
  static constexpr std::string_view kName = "joint_subspace";
};
// qdd: ABA's kJointAcceleration block.
// Example: auto qdd = view.Field<RK4Field::kJointAcceleration>();
template <>
struct RK4FieldTraits<RK4Field::kJointAcceleration> {
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};
// q: ABA's kJointPosition block.
// Example: auto q = view.Field<RK4Field::kJointPosition>();
template <>
struct RK4FieldTraits<RK4Field::kJointPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
// qd: ABA's kJointVelocity block.
// Example: auto qd = view.Field<RK4Field::kJointVelocity>();
template <>
struct RK4FieldTraits<RK4Field::kJointVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};
// q_n, private scratch.
// Example: auto q_start = view.Field<RK4Field::kStartPosition>();
template <>
struct RK4FieldTraits<RK4Field::kStartPosition> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// qd_n, private scratch.
// Example: auto qd_start = view.Field<RK4Field::kStartVelocity>();
template <>
struct RK4FieldTraits<RK4Field::kStartVelocity> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// The weighted sum of k_v, private scratch.
// Example: auto qd_sum = view.Field<RK4Field::kVelocitySum>();
template <>
struct RK4FieldTraits<RK4Field::kVelocitySum> {
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// The weighted sum of k_a, private scratch.
// Example: auto qdd_sum = view.Field<RK4Field::kAccelerationSum>();
template <>
struct RK4FieldTraits<RK4Field::kAccelerationSum> {
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
static_assert(engine::spec::FieldTraitsLike<RK4Field, RK4FieldTraits>);

// RK4's View.
using RK4View = engine::view::ViewFactory<RK4Field, RK4FieldTraits>;
static_assert(engine::spec::ViewLike<RK4View, RK4Field>);

// The topology RK4's rows follow.
using RK4Topology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<RK4Topology>);

// Classical RK4, as hosted (registry.hpp).
using RK4Algorithm = engine::Algorithm<RK4Field, RK4FieldTraits>;
static_assert(engine::AlgorithmLike<RK4Algorithm>);

}  // namespace achilles::algorithms::rk4
