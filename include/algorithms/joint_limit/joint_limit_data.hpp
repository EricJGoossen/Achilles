// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The joint limit detector: its fields, their traits and its view.

#pragma once

#include <cstdint>
#include <string_view>

#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/scalar.hpp"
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

namespace achilles::algorithms::joint_limit {

// The joint-limit detector's fields: the collision pipeline's per-joint stage
// (step_lists.hpp's Collision), finding where a joint reaches the end of its
// range, as MJX's _instantiate_limit_slide_hinge does. One row per DOF, dense
// and masked: only kLimitActive says which rows are real, and only the nearer
// end counts. theta_k = s_k . Log(q), so a multi-DOF rotation's limits are a
// box in rotation-vector space, and a rotational range must lie inside
// (-pi, pi). A joint giving no limit fields reads zeros: nothing limited.
enum class JointLimitField : uint8_t {
  // --- ABA inputs (shared, read-only here) ---
  kJointSubspace,  // S
  kJointPosition,  // q

  // --- Per-joint limits (loaded) ---
  kJointLimited,      // bit k: DOF k has a range
  kJointRangeLower,   // per DOF, rad or m
  kJointRangeUpper,   // per DOF, rad or m
  kJointLimitMargin,  // MuJoCo's jnt_margin, rad or m

  // --- Outputs ---
  kLimitDistance,  // per DOF, to the nearer end, < 0 past it; rad or m
  kLimitSide,      // per DOF, +1 lower / -1 upper: the Jacobian is side * e_k
  kLimitActive,    // bit k: DOF k limited and within the margin

  kCount
};
static_assert(engine::spec::FieldEnumLike<JointLimitField>);

// How each JointLimitField is stored (the specializations below).
// Example: JointLimitFieldTraits<JointLimitField::kLimitSide>::SharedAs
template <JointLimitField F>
struct JointLimitFieldTraits;

// A per-joint field on ABA's TopologicalOrdering, so every field lines up row
// for row with ABA's blocks.
// Example: struct Traits<kJointRangeLower> : RowField<JointCoordsAssembler>
template <typename A>
struct RowField {
  using Assembler = A;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// A RowField shared through Slot.
// Example: struct Traits<kJointPosition> : SharedRowField<TransformAsm, Slot>
template <typename A, typename Slot>
struct SharedRowField : RowField<A> {
  using SharedAs = Slot;
};

// --- ABA (shared) ---
// S: ABA's kJointSubspace block.
// Example: auto S = view.Field<JointLimitField::kJointSubspace>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointSubspace>
    : SharedRowField<Matrix6x6Assembler<ScalarOperationT>, JointSubspaceSlot> {
  static constexpr std::string_view kName = "joint_subspace";
  using Layout = policy::layout::BlockedLayout;
};
// q: ABA's kJointPosition block.
// Example: auto q = view.Field<JointLimitField::kJointPosition>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointPosition>
    : SharedRowField<TransformAssembler<ScalarOperationT>, JointPositionSlot> {
  static constexpr std::string_view kName = "joint_position";
};

// --- Per-joint limits ---
// Which DOFs have a range, loaded.
// Example: auto limited = view.Field<JointLimitField::kJointLimited>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointLimited>
    : RowField<JointMaskAssembler> {
  static constexpr std::string_view kName = "joint_limited";
};
// Each DOF's lower end, loaded.
// Example: auto lower = view.Field<JointLimitField::kJointRangeLower>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointRangeLower>
    : RowField<JointCoordinatesAssembler> {
  static constexpr std::string_view kName = "joint_range_lower";
};
// Each DOF's upper end, loaded.
// Example: auto upper = view.Field<JointLimitField::kJointRangeUpper>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointRangeUpper>
    : RowField<JointCoordinatesAssembler> {
  static constexpr std::string_view kName = "joint_range_upper";
};
// The joint's margin, loaded and shared with the contact solver.
// Example: auto margin = view.Field<JointLimitField::kJointLimitMargin>();
template <>
struct JointLimitFieldTraits<JointLimitField::kJointLimitMargin>
    : SharedRowField<ScalarAssembler<ScalarOperationT>, JointLimitMarginSlot> {
  static constexpr std::string_view kName = "joint_limit_margin";
};

// --- Outputs ---
// Each DOF's distance to its nearer end, shared with the contact solver.
// Example: auto distance = view.Field<JointLimitField::kLimitDistance>();
template <>
struct JointLimitFieldTraits<JointLimitField::kLimitDistance>
    : SharedRowField<JointCoordinatesAssembler, JointLimitDistanceSlot> {};
// Each DOF's nearer end, shared with the contact solver.
// Example: auto side = view.Field<JointLimitField::kLimitSide>();
template <>
struct JointLimitFieldTraits<JointLimitField::kLimitSide>
    : SharedRowField<JointCoordinatesAssembler, JointLimitSideSlot> {};
// Each DOF's active bit, shared with the contact solver.
// Example: auto active = view.Field<JointLimitField::kLimitActive>();
template <>
struct JointLimitFieldTraits<JointLimitField::kLimitActive>
    : SharedRowField<JointMaskAssembler, JointLimitActiveSlot> {};
static_assert(engine::spec::
                  FieldTraitsLike<JointLimitField, JointLimitFieldTraits>);

// The joint-limit detector's View.
using JointLimitView =
    engine::view::ViewFactory<JointLimitField, JointLimitFieldTraits>;
static_assert(engine::spec::ViewLike<JointLimitView, JointLimitField>);

// The topology the detector's rows follow.
using JointLimitTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<JointLimitTopology>);

// The joint-limit detector, as hosted (registry.hpp).
using JointLimitAlgorithm =
    engine::Algorithm<JointLimitField, JointLimitFieldTraits>;
static_assert(engine::AlgorithmLike<JointLimitAlgorithm>);

}  // namespace achilles::algorithms::joint_limit
